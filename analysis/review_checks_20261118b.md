# Review checks, 18 Nov 2026, round b (branch timing-fix-20261110; no paper text, robot or config changes)

## 1. Actuator delay consistency (read-only; nothing recomputed)
**Definitions.**
- **T (actuator dead time):** FOPDT fit of platform `cmd_vel` -> reported wheel speed (mean `joint_states` x 0.098), both on the recorder's bag receive time (`sysid/fit_actuator.m`, `battery_lag.py`, S1 refit all the same). Yaw: `w_cmd` -> gyro (`w_imu`, model) or wheel-derived.
- **0.08 s "reporting delay" (`P.sens.mcu_delay`):** not measured. It is set equal to the 26 Oct sine-sweep T. It is placed on the measurement side of wheel and gyro (4 samples), and `sk_timing` sets physical dead time `Tphys = max(T - 0.08, 0)`.
- **Lidar:** latency = 0.152 (bag receive - header stamp, median) - 0.19 + 0.08 = 0.042 s; stamp offset = 0.19 - 0.08 = 0.11 s on the wheel time line; EKF `lidar_time_offset` 0.19.
- **Simulink transport delay:** `max(Tphys, Ts.base)` (1 ms).

**Clamp: yes, and T values are all against the same reference** (cmd -> reported wheel speed, same time base). Cases whose T < 0.08 get Tphys = 0 while the 0.08 s measurement delay stays, so the model has 0.08 s cmd -> measurement against the fitted T:
| case | T v / w | model cmd->meas. v / w |
|---|---|---|
| design nominal | 0.08 / **0** | 0.08 / **0.08** (w +0.08 s) |
| design steps | 0.08 / 0.08 | 0.08 / 0.08 (at the clamp boundary, consistent) |
| design sysid_upper | 0.10 / 0.10 | 0.10 / 0.10 (Tphys 0.02) |
| S1 (a) | **0.025** / 0.08 | 0.08 (+0.055 s) |
| S1 (b) | 0.066 / 0.08 | 0.08 (+0.014 s) |
| belt, comparison_2026110x (not design) | 0.06 / 0 | 0.08 |
Also: S1 cmd->imu cross-correlation lag is 0.100 against 0.066 for the wheel (gyro 0.033 later), whereas the model puts the same 0.08 on both. The 0.025 + tau 0.035 and 0.066 agree (tau + T = 0.06). T and tau trade off (tau + T is the stable quantity).

**Affected?**
- **Design Ms 1.455, Pareto, gains, delay sweep (Fig. 8): not affected.** Longitudinal T is >= 0.08 in all three design cases (no clamp), the worst case is sysid_upper (unclamped, both channels) and sets the bound. The only clamped design item is the nominal lateral channel (+0.08 s, conservative); its lateral Ms (1.33) is below the upper-corner 1.40 that defines the bound (comparison_20261107 margins). Nominal-case nonlinear sims carry that extra lateral delay (y metrics only, not the x belt-start peak).
- **S1 Ms (1.30 / 1.27 / 1.31 / 1.24): conservative, not wrong.** They contain 0.08 s cmd -> measurement, not the fitted 0.025 s (cases a and b identical for that reason). The Ms with a true 0.025-0.066 s would be lower; the "all below the bound" claim stands.
- **Paper claims that change in wording:** (i) "T includes the platform's 0.08 s reporting delay" (Table 3 caption, App. C) is inconsistent with S1 T = 0.025 and belt T = 0.06: the 0.08 s is an assumption, at most 0.025 s if it were a constant property; (ii) the S1 sentence "same values because T is shorter than the MCU delay already in the model" is true but should say the S1 model keeps 0.08 s, i.e. is pessimistic by 14-55 ms; (iii) "design Ms with the S1 fit" is really "with the S1 tau and the design dead time".

## 2. Noise paths (`analysis/review_checks/noise_paths.m`, `.csv`, macros `NoiseLidar*`, `NoiseWheel*`)
Peak gain <= 5 Hz through the linear EKF input, both loops closed; design = worst of the three lag cases, S1 in brackets.
| controller | lidar x [m] -> v_cmd [1/s] | wheel speed -> v_cmd [-] |
|---|---|---|
| tuned PID | 9.2 (7.2) | 1.35 (1.00) |
| SMC (PI eq.) | 7.3 (6.2) | 1.10 (0.85) |
| ADRC | 4.0 (3.8) | 1.23 (1.07) |
| baseline PID | 6.6 (5.7) | 1.15 (0.91) |
Lidar path: PID 1.4x baseline, ADRC 0.6x (peaks near 0.5-1 Hz). Wheel path nearly equal (0.85-1.35), so the PID's extra command noise is lidar-driven. Matches the hardware ordering PID > baseline/SMC > ADRC.

## 3. Equal noise budget (`realistic_pareto.m`, `realistic_pareto_*.csv`)
Realistic hardware-calibrated noise, sysid_upper, 3 seeds, gains from the stored Ms 1.455 sweeps (no new search), baseline 71.8 mm / 5.63 mm/s.
- Chosen designs: PID 48.5 mm at 7.58 mm/s (**1.35x** baseline), PI 70.4, SMC 70.1, ADRC 123.5 mm.
- **A 1.5x cap is not binding in the realistic model** (PID already 1.35x): the advantage holds (48.5 vs 70-72 mm).
- On hardware the PID is 8.07 / 4.84 = **1.67x**. Scaling that to 1.5x means about 6.8 mm/s in the sim; the PID frontier there is **58-62 mm** (0.7;0.2 -> 62.3 at 6.68; 1;0.2 -> 58.2 at 6.88). Advantage over baseline/SMC/PI (70-72) shrinks from about 23 mm to about 10-13 mm, still ahead; ADRC is far behind at 3.7 mm/s. At a 1.0x cap the PID frontier (83.6 at 5.54) is worse than the baseline. Sub-cap values are upper bounds (rays were only taken at their Ms edge, not scaled down).
- **5.8 vs 4.8 mm/s:** same signal (std of `v_cmd`), different runs and windows. 5.8 (App. C) = the robot PID on 28 Oct, G2c, one run, 40-90 s (`lab_results_20261028`, the calibration target). 4.8 (main text) = median of the two baseline protocol runs of 11 Nov (4.61, 5.08), 20 s before the first step. Not comparable one to one.

## 4. D-term
Fig. 3 / noise-check data at Ms 1.455: optimised PI 69.5 mm (realistic 70.1) vs tuned PID 49.8 mm (realistic 47.8). Tuned PID with D = 0 and the same kp = ki = 2.58: **Ms 1.887** (violates the bound), realistic peak 48.7 mm (47.8 with D; kd 0.09: Ms 1.635, 48.3 mm). So D does not shorten the peak directly (about 1 mm); it makes the higher kp, ki (1.25x, 5x the PI) admissible under Ms 1.455.

## 5. Lateral steady state (`lateral_ss.py`, `lateral_ss.csv`; consistency check, not proof)
- **PID:** y' = vb yaw + dy, yaw' = w + dpsi, w = -kpsi eyaw - ky ey, kpsi = 2 zeta wn, ky = wn^2/vb. Steady: yaw = -dy/vb, w = -dpsi -> **y_ss = (dpsi + kpsi dy/vb)/ky = vb dpsi/wn^2 + 2 zeta dy/wn. Verified.** With `ki_y` > 0: y_ss = 0.
- **ADRC:** ESO z2 = b0 dpsi (matched, cancelled); law gives wc^2 y = -2 wc yd, yd = -dy -> **y_ss = 2 dy/wc_y**, independent of dpsi; dy is not seen (yd is kinematic).
- Law check: logged mean w_cmd equals the PID law at the logged mean errors (e.g. PID-slow 0.644 / 0.644 mrad/s; PID 5.29 / 5.24).
- dpsi from the logs (mean w_cmd, k = 1; ADRC also z2/b0): ADRC ESO -0.43 .. -0.59 mrad/s at 1.0 km/h (-1.0 at 1.5), same sign as the PID runs' w_cmd; |dpsi| 0.2-1.2 mrad/s.
- PID wn 1.0 (11 / 13 Nov): predicted |y| <= 0.4 mm for those dpsi; observed -0.9 .. +0.7 mm. **PID-slow** (wn 0.2262, 5.4 m per rad/s): dpsi -0.4 .. -0.6 mrad/s predicts -2 .. -3 mm; observed **-5.8 and -7.6 mm**: right sign and order, 2-3x under; closing it needs dy of -0.3 .. -0.6 mm/s (windows 20-54 s, not fully stationary).
- **ADRC centring:** protocol runs +-0.25 mm (dy < 0.03 mm/s); box run -1.5 mm (dy -0.17 mm/s). At 1.5 km/h ADRC -4.5 mm (dy -0.5 mm/s) and PID -1.9 mm (dy needed -0.94 mm/s): same sign, same order, so an unmatched drift of about -0.5 .. -1 mm/s at 1.5 km/h is consistent with both laws.

## 6. Parameters (nothing implemented)
- Lateral PID integral: **`pid.ki_y`** (default 0, in the law since the start; anti-windup `pid.kt_y` 5; reset on low-speed mode / engage). Runtime-settable.
- ADRC lateral ESO compensation off: **`adrc.wo_y = 0`** (z2' = wo^2 e = 0, z2 stays at its initial 0; law = -wc^2 ey - 2 wc yd, i.e. a PID with zeta 1, wn = wc_y). Set it **before engaging**: engage / `~/reset` / controller change reset z2 to 0; if set while engaged z2 freezes at its current value. No range check on the parameter was found.

## 7. Fig. 5
5b/5c bars replaced by per-controller time series (x error and console speed), labelled n = 1, exploratory: `paper/scripts/fig5_velocity.py`, `build_rand_traces.py`, `paper/data/rand_traces.csv`. Caption text not edited (still describes bars).

## 8. docs/LAB_NEXT.md
(a2) open-loop steps 0.05 / 0.1 rad/s, 1.0 s; (b) PID-slow zeta 0.8 (wn 0.2262), 3-4 box runs, camera on, interleaved with ADRC; (d) drift test A PID-slow, B + `pid.ki_y` 0.01 (proposed, margin not checked), C ADRC, D ADRC `wo_y` 0, 2 runs x 3 min each, interleaved, camera on; ZED off after every boot.

## Which paper claims change
Table 3 / App. C wording on the 0.08 s (item 1); S1-Ms sentence (item 1); command-noise statement (hardware 1.67x vs the 1.5x design limit already there; equal-budget result item 3); 5.8 vs 4.8 explanation (item 3); Fig. 5 caption (item 7). No number of the design Ms, Pareto, gains or delay sweep changes.

## 9. Lateral `ki_y` / `wo_y = 0` margin check (`review_checks/lateral_ki_margin.py`, output `lateral_ki_margin.txt`)
Simplified lateral loop: yaw rate = K e^(-Ts)/(tau s+1) * w_cmd, y' = vb yaw (vb 0.27); no EKF, lidar delay, deadband or saturation; identified lags used as tau with T = 0. Plants: design (1, 0.111, 0.08), identified 0.89/0.16 and 0.66/0.40.
- PID-slow wn 0.2262, `ki_y` 0.01: all stable. zeta 1.0 Ms 1.08 / 1.05 / 1.11, slowest pair Re -0.067 .. -0.074 (lightly damped); zeta 0.8 Ms 1.07 / 1.05 / 1.15, slowest Re -0.123 / -0.108 / -0.080. `ki_y` 0.005: Ms <= 1.13, slowest pole about -0.034 (slower correction). Without integral Ms 1.05-1.12.
- ADRC `wo_y` = 0: equals PID-slow zeta 1.0 with ki 0; stable, Ms 1.08 / 1.06 / 1.11, poles -0.16 .. -0.21. It will drift with dpsi (intended for test D).
- Not covered: estimator, lidar timing, deadband, saturation. 0.01 judged safe; keep the 15 mm abort.
