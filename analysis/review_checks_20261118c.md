# Review checks, 18 Nov 2026, round c (branch timing-fix-20261110; offline only, no paper text, robot or config changes)

Scripts and outputs: `analysis/review_checks_c/` (one commit per item); result CSVs byte-identical in `paper/data/` with provenance in `paper/README.md` ("Review checks 18 Nov, round c") and macros in `tex/numbers.tex` (80 new, none changed). S1 = 11 Nov, S2 = 13 Nov (my reading of the names). Every number below is from the logs or the models named; nothing was tuned.

## 1. Drift steadiness (`drift_extrapolate.py`)
Window = belt start + 20 s .. belt stop - 3 s (21-64 s), EKF y. First-order fit y(t) = y_inf + (y0 - y_inf) exp(-(t - t0)/tau) with the slowest closed-loop pole of the simplified lateral loop (tau: A, D 4.7-6.1 s; C 4.6-6.1 s; B (ki_y 0.01) 13.5-14.9 s; three plants). Fitting tau freely is not determined (profile spans 1-300 s in most runs), so it is not used.

| group | window mean (mm) | y_inf, long tau (mm) | slopes r1 / r2 [95 % block bootstrap] (mm/min) |
|---|---:|---:|---|
| A PID-slow | +7.0 | **+7.0** | +2.1 [-0.7, +5.0] / -0.1 [-9.4, +9.1] |
| B + ki_y 0.01 | -1.2 | **-1.0** | +2.4 [-1.3, +6.2] / +1.5 [-0.9, +4.1] |
| C ADRC | +10.3 | **+11.3** | +7.9 [+2.2, +14.0] / +8.7 [-0.8, +17.0] |
| D ADRC wo 0 | +7.9 | **+7.9** | -2.7 [-5.1, +0.5] / -3.2 [-6.8, 0.0] |

- Extrapolation moves y by 1.1 mm (C) and <= 0.15 mm for A, B, D: the windows are long against tau, so the offsets are steady states, not transients.
- **After extrapolation:** B separates from all (A-B +8.1, D-B +9.0, C-B +12.3 mm). C vs A / D: +4.3 / +3.4 mm (window means +3.3 / +2.3), separated. **A vs D: +0.9 mm, not separated** (the block bootstrap gives [0.4, 2.5] but the windows hold only 1-2 cycles of the 15-50 s oscillation, so treat that interval as optimistic).
- C is still rising (+8 mm/min in both runs, r1 significant); a 5-6 s loop cannot explain a rise 20-50 s after the start, so something slower than the loop moves (dy or the reference), and C's settled value may be above 11.3.

## 2. dy vs reference misalignment (`yaw_vs_reference.py`, `refaxis_icp.py`, `tag_rel_yaw.py`)
- **Per run (8 drift runs):** vb sin(mean yaw) = -1.09 .. -1.25 mm/s; dy fitted from y' = vb sin(yaw) + dy (window slope of y minus that term) = +1.11 .. +1.30 mm/s. They agree to the y slope (<= 0.14 mm/s) because steady state closes the kinematics: the 0.24 deg and dy = +1.1 mm/s are one fact, not two tests.
- **Reference heading:** the localizer defines the reference frame at the robot pose when it is captured (log: "capturing reference: 20 scans at target (0.030, 0.000, 0.000 rad)"), so yaw 0 = however the robot was parked. Captures: 11 Nov cloud (8057 pts) used 13 Nov and 18 Nov until 15:31; 18 Nov 15:31:37 (7599 pts; drift runs, pidslow08 / 10; **not on disk**), 16:14:33 (7673) and 16:14:54 (7541 pts, the saved file; adrc_r5). 2-D ICP between the two saved clouds: the 18 Nov frame is rotated **+0.525 deg** against the 11 Nov frame (0.507 at inlier radius 0.08 m; 0.30 m is unstable (0.97 deg) and not used).
- **Test:** hold yaw (steady window mean) on 13 Nov, 1.0-1.5 km/h, PID / SMC / ADRC: **+0.09 deg** (11 Nov: -0.03 on the same cloud, so day-to-day scatter ~0.1). Predicted on the 18 Nov cloud: +0.09 - 0.525 = **-0.44 deg**. Observed: adrc_r5 (on that cloud) **-0.35**; pidslow08 / 10 (15:31 cloud) -0.42 / -0.36; drift runs -0.23 .. -0.27. **So the offset follows the reference heading to about 0.1-0.2 deg: yes, mostly a reference / belt-axis misalignment.**
- **Separable from physical lateral slip? Not with these data.** hold yaw = (belt axis in the reference frame) + (slip angle); a changed reference moves only the first term. The observed change (-0.3 .. -0.5 deg) vs ICP -0.525 leaves a residual <= 0.1-0.2 deg (<= 0.5 mm/s), inside the run-to-run scatter. The absolute split needs the belt axis in the reference frame: it is not in the cloud; tag 0 relative to tag 3 in the drift videos has 2.1-2.6 deg per-frame sd and run medians spread 2.3 deg, unusable at 0.24 deg. Speed dependence (angle constant vs dy constant) on 13 Nov: +0.08 deg at 1.0 vs +0.06 .. +0.11 at 1.5 km/h, resolution ~0.03 deg, undecided. Decisive test (not run): capture the reference twice with the robot deliberately yawed +-0.5 deg, or one session at 1.0 / 2.0 km/h with a single reference.

## 3. Lidar timing budget (`timing_budget.py`, `scan_stamps.py`)
| piece | ms | source |
|---|---:|---|
| driver stamp | sweep **start** (first point = stamp, last +99.9, mean +50.0) | raw clouds 26 Oct and 11 Nov (18 Nov bags have no scan topic; same `use_timestamp_type 1`, receive time) |
| pose reference time | mid sweep, +50 | rigid registration of the 100 ms sweep, no deskew |
| wheel / IMU lag behind physical | +80 | **assumed** (`sens.mcu_delay` = 26 Oct sine-sweep T), not measured separately; IMU / joint_states message age 15 / 0.1 ms (host-stamped on arrival) |
| **sum on the wheel line** | **130** (180 if end-of-sweep) | vs **190** compensated, **232** refit: **60 / 102 ms unexplained** |

- Not part of the offset: lidar_pose age (receive - stamp) 147 ms on 18 Nov (146-151; 11 Nov 150; 13 Nov 163, up to 317 under load) = sweep 100 + cloud assembly 3.5 + localizer 44 (`latency_ms` median, p95 53; registration 13.9 ms). Run medians of age - latency are 103.4 ms on every run.
- EKF: pose applied at stamp + lidar_time_offset with history replay (exact); at 0.19 it waits 43 ms after arrival for the wheel state (85 ms at 0.232).
- To close the budget the wheel / IMU data would have to lag the physical motion by 140 ms (190) or 182 ms (232), not 80, or belt compliance contributes (28 Oct phase test: 150-240 ms at 1-1.75 Hz). The data cannot say which.

## 4. Lateral design (`lateral_design_full.m`; full model = `station_keeping.slx` linearised with the EKF, exact dead time, worst case sysid upper)
Reproduces the stored values: PID wn 1 / zeta 0.8 **1.401**, ADRC wc 0.2262 / wo 1.131 **1.400**.
- **The ESO sets it, not wc:** ESO off (PID zeta 1, wn = wc) = **1.083**. At wc 0.2262, Ms grows with wo: 0.5 -> 1.259, 1.131 -> 1.400, 2 -> 1.535, 3 -> 1.693. The rule fixes wo/wc = 5, so Ms 1.401 pins wc (ratio 5: wc 0.1 -> 1.239, 0.15 -> 1.299, 0.3 -> 1.512, 0.45 -> 1.796). The Ms peak sits at 1.27 rad/s, next to wo.
- **Which element (ADRC, sysid upper, 1.400):** yaw actuator lag 125 -> 1 ms **1.249** (largest, -0.15); EKF removed (ideal state) 1.294 (-0.11); physical dead time 20 -> 0 ms 1.374 (-0.03); lag and dead time both 1.228; ideal state with no lag and no delay 1.144 (floor: the ESO with the 50 Hz / 10 ms sampling). **Lidar latency 42 -> 2 ms: 1.400, no effect** (lidar enters through the EKF replay). The reduced-order ESO has no actuator model: the 0.125 s lag and 0.1 s delay (incl. the 0.08 s MCU, which also delays the measured y_m = vb sin(psi)) look like a disturbance it chases at 1.13 rad/s. Same lag dominance in the PID reference (1.401 -> 1.175 without lag).
- **PID-slow wn 0.2262 with ki_y 0.01:** zeta 1.0 **1.083** (PM 67.5 deg, 68.6 without), zeta 0.8 **1.072** (PM 59.2, 62.2 without); nominal 1.071 / 1.061, steps 1.065 / 1.056; ki_y 0.005 identical. Far below 1.401; the integral adds no new low-frequency peak.
- Analytic loop (`lateral_design.py`) cross-check only: PID 1.437, ADRC 1.244 (no estimator), so the full-model numbers are used.

## 5. Box per-run table (`box_runs_s2_18nov.csv`, supplementary)
S2 (11 runs, 22 impacts) and 18 Nov (3 runs, 1 impact each); per impact lists in the CSV.
- Pre-impact y: **18 Nov +8.0 / +11.7 / +12.1 mm** (yaw -0.42 / -0.36 / -0.35 deg) vs S2 **-8.9 .. +0.9 mm** (yaw -0.30 .. +0.47).
- Localizer latency p95 (run): 75-82 ms vs 99-124 ms. Supervisor events: 18 Nov 5 each (all faulted); S2 0-13 (PID / SMC 0-13, ADRC / PID-slow 0-3).
- Peak |w_cmd| 0-3 s after the impact: PID 0.13-0.15, SMC 0.07-0.10, ADRC / PID-slow 0.007-0.013 rad/s (18 Nov 0.009-0.010). Yaw p-p (EKF, -0.5 .. +4 s; not the `box_hits` definition): 18 Nov 1.15-1.57 deg, S2 1.5-3.2.
- Camera lateral: S2 where recorded 15-25 mm p-p per hit (calibrated); none for 6 of 11 S2 runs. **18 Nov: not reliable.** New tripod position (camera_moved, reference shift 215-225 mm / 8-9 deg, live calibration invalid); tag 3 relative pose too noisy; tag 0 along an axis fitted to the lidar y gives 28-29 mm p-p at r = 0.85-0.88 against 44-58 mm lidar: indicative only, not independent.

## 6. Run inventory (`hardware_runs.csv`)
51 bags: S1 19, S2 19, 18 Nov 13; 30 in the paper dataset (`runs.csv`, last bag per label). Columns: date, time, controller and lateral parameters (law-fitted from the logged `p_yaw` / `p_y`: PID wn 1.00 / 0.226, zeta 0.80 / 1.00 / 0.82 as set; ADRC and SMC from defaults / lab sheet, flagged "not logged"), experiment, console and true belt speed (18 Nov tape fit applied to all days), camera, impacts, supervisor events, faults, analyses (P paper dataset, B box comparison, D drift, T lidar refit, L lateral steady state, C / O 18 Nov checks, Y yaw check, Q timing) and exclusion reasons.
- Excluded or flagged: 3 smoke runs; 4 earlier bags of a repeated label (false starts); early box test `box_pid_r1`; S1 `box25_pid_r1` (not in the box comparison); the 4 rand runs from the lidar refit; `cal_static3` (324 s without lidar poses); `yaw_ol_r1` (belt stopped).
- **One 18 Nov ADRC box run is unrecorded** (the 4/9 variant in the 18 Nov README) and has no bag, so it is not in the inventory.
