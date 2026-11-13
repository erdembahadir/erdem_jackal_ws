# Lateral validation from existing hardware data (14 Nov 2026, PC only)

Script `analysis/lateral/lateral_validation.py` (`report`), CSVs next to this file. Runs: 11 Nov protocol runs at 1.0 km/h (tuned PID r1-r3, baseline PID r1-r2, SMC r1-r3, ADRC r1-r3), 13 Nov fast15 (1.5 km/h, PID / SMC / ADRC r1), 13 Nov box runs (PID r2-r4, SMC r2-r4, ADRC r2-r4, pidslow r1-r2). Lidar pose with header stamps, supervisor command `/<ns>/cmd_vel`, IMU gyro z. Hit timing as in `analysis/disturbance/box_hits_20261113.py`.

## A1. +10 mm y steps (protocol runs): per run

Overshoot / rise / settling from `protocol_metrics` (lidar pose); 2nd-order fit of the normalised response 0-20 s after the step (wn, zeta, dead time, gain A); noise = detrended y std in the 20 s before the step, SNR = 10 mm / noise.

| run | group | out: OS [%] / rise [s] | out: wn / zeta / td / A (R2) | back: OS [%] / rise [s] | back: wn / zeta (R2) | noise [mm] / SNR |
|---|---|---|---|---|---|---|
| proto_pid_10_r1 | pid | 45 / 2.1 | 1.10 / 0.31 / 0.35 / 1.03 (0.72) | 71 / 1.7 | 1.00 / 0.07 (0.86) | 1.5 / 7 |
| proto_pid_10_r2 | pid | 28 / 3.2 | 0.64 / 0.43 / 0.17 / 0.96 (0.65) | 59 / 2.9 | 1.04 / 0.20 (0.83) | 2.4 / 4 |
| proto_pid_10_r3 | pid | 18 / 2.7 | 1.76 / 1.10 / 0.00 / 1.00 (0.67) | 86 / 0.8 | 1.12 / 0.17 (0.86) | 3.2 / 3 |
| proto_pidbase_10_r1 | pidbase | 123 / 0.6 | 1.03 / 0.07 / 0.86 / 1.07 (0.83) | 72 / 2.5 | 0.58 / 0.46 (0.38) | 1.6 / 6 |
| proto_pidbase_10_r2 | pidbase | 19 / 1.7 | 1.00 / 0.58 / 0.29 / 0.98 (0.82) | 86 / 1.0 | 1.03 / 0.13 (0.89) | 1.7 / 6 |
| proto_smc_10_r1 | smc | 25 / 2.6 | 1.31 / 1.08 / 0.63 / 0.99 (0.79) | 30 / 1.2 | 1.13 / 0.22 (0.83) | 1.6 / 6 |
| proto_smc_10_r2 | smc | 63 / 1.2 | 1.02 / 0.08 / 1.33 / 0.98 (0.89) | 40 / 2.5 | 0.81 / 0.76 (0.76) | 1.5 / 7 |
| proto_smc_10_r3 | smc | 20 / 3.3 | 0.55 / 0.51 / 0.00 / 0.94 (0.86) | 22 / 1.1 | 2.48 / 0.97 (0.87) | 1.7 / 6 |
| proto_adrc_10_r1 | adrc | 10 / 11.2 | 0.27 / 0.48 / 2.48 / 0.68 (0.89) | 0 / nan | 0.24 / 0.54 (0.70) | 1.6 / 6 |
| proto_adrc_10_r2 | adrc | 29 / 11.6 | 0.15 / 1.86 / 0.00 / 2.00 (0.86) | 0 / 13.4 | 0.15 / 0.05 (0.50) | 1.4 / 7 |
| proto_adrc_10_r3 | adrc | 10 / 13.7 | 0.56 / 1.67 / 0.92 / 0.88 (0.79) | 0 / 17.6 | 0.18 / 3.00 (0.66) | 1.3 / 8 |
| fast15_pid_r1 | pid | 23 / 5.3 | 2.17 / 1.49 / 0.30 / 0.95 (0.51) | 114 / 0.5 | 1.22 / 0.11 (0.77) | 2.2 / 5 |
| fast15_smc_r1 | smc | 4 / 18.1 | 1.12 / 1.04 / 0.00 / 0.98 (0.57) | 85 / 2.4 | 1.50 / 0.15 (0.76) | 2.6 / 4 |
| fast15_adrc_r1 | adrc | 0 / nan | 0.44 / 0.51 / 3.00 / 0.54 (0.72) | 60 / 1.9 | 0.30 / 0.18 (0.52) | 1.5 / 6 |

**Per controller** (median [min .. max], both step directions pooled for wn / zeta; out and back overshoot separately):

| group | OS out [%] | OS back [%] | wn [rad/s] | zeta | design wn / zeta |
|---|---|---|---|---|---|
| pid | 25 [18 .. 45] (n 4) | 79 [59 .. 114] (n 4) | 1.11 [0.64 .. 2.17] (n 8) | 0.25 [0.07 .. 1.49] (n 8) | 1.0 / 0.8 |
| pidbase | 71 [19 .. 123] (n 2) | 79 [72 .. 86] (n 2) | 1.01 [0.58 .. 1.03] (n 4) | 0.30 [0.07 .. 0.58] (n 4) | 1.0 / 0.8 (same lateral law) |
| smc | 22 [4 .. 63] (n 4) | 35 [22 .. 85] (n 4) | 1.12 [0.55 .. 2.48] (n 8) | 0.64 [0.08 .. 1.08] (n 8) | about 1.2 / 1.2 (linear, sim) |
| adrc | 10 [0 .. 29] (n 4) | 0 [0 .. 60] (n 4) | 0.26 [0.15 .. 0.56] (n 8) | 0.53 [0.05 .. 3.00] (n 8) | 0.226 / 1.0 (+ ESO) |

## A3. Plant identified from the recorded commands (w_cmd -> gyro z, yaw -> y)

Least squares over the belt run: gyro z = k * deadband(lag(w_cmd(t - T), tau)) + b (grid over T 0-0.4 s, tau 0-0.7 s, deadband 0-8 mrad/s); kinematics dy/dt = g vb sin(yaw) + l dyaw/dt + c (1 s smoothing). Closed-loop data: the yaw rate driven by the belt / terrain is part of the residual (R2), and the fit is only meaningful where the command carries most of the yaw rate.

| run | group | k | T [s] | tau [s] | deadband [rad/s] | R2 | w_cmd std / gyro std [mrad/s] | kinematic g | lever l [m] | lateral drift c [mm/s] |
|---|---|---:|---:|---:|---:|---:|---|---:|---:|---:|
| proto_pid_10_r1 | pid | 0.65 | 0.00 | 0.30 | 0.000 | 0.31 | 9.1 / 9.6 | 1.36 | -0.14 | +0.31 |
| proto_pid_10_r2 | pid | 0.65 | 0.00 | 0.40 | 0.000 | 0.33 | 9.7 / 9.4 | 1.19 | -0.17 | +0.11 |
| proto_pid_10_r3 | pid | 0.67 | 0.00 | 0.40 | 0.000 | 0.38 | 11.0 / 10.6 | 1.27 | -0.13 | -0.07 |
| proto_pidbase_10_r1 | pidbase | 0.68 | 0.00 | 0.40 | 0.000 | 0.53 | 13.9 / 11.6 | 1.28 | -0.14 | +0.06 |
| proto_pidbase_10_r2 | pidbase | 0.68 | 0.00 | 0.40 | 0.000 | 0.39 | 9.5 / 9.1 | 1.17 | -0.09 | -0.06 |
| proto_smc_10_r1 | smc | 0.61 | 0.00 | 0.20 | 0.000 | 0.17 | 5.4 / 7.3 | 1.33 | -0.19 | +0.23 |
| proto_smc_10_r2 | smc | 0.66 | 0.00 | 0.40 | 0.000 | 0.29 | 8.4 / 8.8 | 1.41 | -0.19 | +0.02 |
| proto_smc_10_r3 | smc | 0.66 | 0.00 | 0.30 | 0.000 | 0.18 | 5.5 / 7.3 | 1.14 | -0.10 | -0.06 |
| proto_adrc_10_r1 | adrc | 3.23 | 0.26 | 0.00 | 0.000 | 0.09 | 0.6 / 6.0 | 1.06 | -0.98 | +0.14 |
| proto_adrc_10_r2 | adrc | 2.87 | 0.26 | 0.00 | 0.000 | 0.09 | 0.7 / 6.5 | 0.73 | -0.55 | -0.02 |
| proto_adrc_10_r3 | adrc | 2.10 | 0.26 | 0.00 | 0.000 | 0.04 | 0.6 / 5.9 | 1.09 | -0.17 | -0.06 |
| fast15_pid_r1 | pid | 0.83 | 0.08 | 0.00 | 0.000 | 0.25 | 5.8 / 9.5 | 1.27 | -0.22 | -1.09 |
| fast15_smc_r1 | smc | 1.03 | 0.08 | 0.05 | 0.000 | 0.15 | 3.6 / 8.8 | 1.30 | -0.41 | -1.08 |
| fast15_adrc_r1 | adrc | 3.72 | 0.02 | 0.00 | 0.000 | 0.05 | 0.5 / 7.6 | 0.99 | -1.01 | -0.73 |
| box25_pidslow_r1 | pidslow | 68.68 | 0.04 | 0.00 | 0.005 | 0.07 | 1.1 / 15.2 | 1.92 | -0.87 | -0.84 |
| box25_pidslow_r2 | pidslow | 2.57 | 0.22 | 0.00 | 0.000 | 0.03 | 1.3 / 17.8 | 1.17 | -1.35 | -0.92 |

Identified plant (median of the 1.0 km/h PID / baseline PID / SMC runs, where the command carries the yaw rate): **yaw-rate gain k = 0.66** (skid-steer: the robot turns at about two thirds of the commanded rate), **lag about 0.40 s** (dead time and lag are not separable from these data), no deadband resolved; **kinematic gain g = 1.28** (dy/dt larger than vb sin(yaw) by about a quarter: lidar yaw under-reads the heading of the lateral motion, or a yaw-correlated lateral slip). For ADRC and pidslow the command is 5-15x smaller than the measured yaw rate (w_cmd std 0.5-1.3 mrad/s, gyro std 6-18 mrad/s): their yaw motion is not command-driven and k is meaningless there.

## A4. Lateral loop on the design plant and on the identified plant (simplified model: no EKF, small angle, 50 Hz controller, no disturbance)

Sanity check: on the design nominal plant this model gives lateral Ms 1.31 (PID) / 1.32 (SMC) against 1.329 / 1.331 of the Simulink linearization (nominal); ADRC 1.17 against 1.356 (the Simulink model includes the EKF and the lidar timing, which matter more for the ESO).

| plant | law | sim y step: OS [%] / wn / zeta | Ms | crossover [rad/s] | PM [deg] |
|---|---|---|---:|---:|---:|
| design nominal (k 1, tau 0.089, T 0.08) | pid | 0.8 / 1.20 / 0.83 | 1.31 | 1.69 | 53 |
| design nominal (k 1, tau 0.089, T 0.08) | pidslow | 0.0 / 0.24 / 1.02 | 1.07 | 0.47 | 72 |
| design nominal (k 1, tau 0.089, T 0.08) | smc | 0.0 / 1.16 / 1.19 | 1.32 | 1.91 | 59 |
| design nominal (k 1, tau 0.089, T 0.08) | adrc | 0.0 / 0.24 / 1.06 | 1.17 | 0.49 | 70 |
| design conservative (k 1, tau 0.125, T 0.08) | pid | 0.6 / 1.25 / 0.84 | 1.38 | 1.67 | 50 |
| design conservative (k 1, tau 0.125, T 0.08) | pidslow | 0.0 / 0.24 / 1.03 | 1.08 | 0.46 | 71 |
| design conservative (k 1, tau 0.125, T 0.08) | smc | 0.0 / 1.24 / 1.24 | 1.39 | 1.89 | 55 |
| design conservative (k 1, tau 0.125, T 0.08) | adrc | 0.0 / 0.24 / 1.08 | 1.21 | 0.50 | 69 |
| identified (k 0.66, tau 0.40, T 0, g 1.28) | pid | 22.9 / 1.08 / 0.43 | 1.94 | 1.16 | 31 |
| identified (k 0.66, tau 0.40, T 0, g 1.28) | pidslow | 3.9 / 0.22 / 0.71 | 1.12 | 0.32 | 59 |
| identified (k 0.66, tau 0.40, T 0, g 1.28) | smc | 4.6 / 1.08 / 0.70 | 1.61 | 1.23 | 39 |
| identified (k 0.66, tau 0.40, T 0, g 1.28) | adrc | 0.0 / 0.29 / 0.82 | 1.74 | 0.36 | 41 |
| identified, lag as dead time (k 0.66, tau 0.10, T 0.30, g 1.28) | pid | 22.4 / 1.19 / 0.43 | 2.11 | 1.24 | 29 |
| identified, lag as dead time (k 0.66, tau 0.10, T 0.30, g 1.28) | pidslow | 3.8 / 0.22 / 0.72 | 1.13 | 0.33 | 59 |
| identified, lag as dead time (k 0.66, tau 0.10, T 0.30, g 1.28) | smc | 2.3 / 1.25 / 0.75 | 1.86 | 1.34 | 37 |
| identified, lag as dead time (k 0.66, tau 0.10, T 0.30, g 1.28) | adrc | 0.0 / 0.30 / 0.84 | 1.72 | 0.36 | 41 |

## A2. Steady lateral behaviour (no step, no box) and post-hit recovery

Quiet windows: protocol runs t0+12..t0+30, x-step back + 8 s .. y step, y back + 10 s .. stop; box runs: belt run minus [laying - 2 s, hit + 15 s] (mostly too short: the first box was laid soon after the belt start). Spectrum: Welch on the detrended lidar y / yaw, length-weighted over the windows. (AR(2) fits were tried and are dominated by the lidar noise; not used.)

| run | group | quiet time [s] | y mean [mm] | y std [mm] | drift [mm/min] | y peak [Hz] | yaw peak [Hz] | belt revolution [Hz] |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| proto_pid_10_r1 | pid | 40 | +0.1 | 1.86 | -2.1 | 0.099 | 0.099 | 0.081 |
| proto_pid_10_r2 | pid | 40 | -0.2 | 2.55 | -0.4 | 0.168 | 0.163 | 0.082 |
| proto_pid_10_r3 | pid | 40 | -0.1 | 2.60 | -3.9 | 0.168 | 0.168 | 0.081 |
| proto_pidbase_10_r1 | pidbase | 40 | +0.3 | 3.36 | -9.9 | 0.168 | 0.168 | 0.081 |
| proto_pidbase_10_r2 | pidbase | 40 | +0.0 | 1.71 | +4.6 | 0.168 | 0.168 | 0.081 |
| proto_smc_10_r1 | smc | 40 | +0.2 | 1.38 | +7.1 | 0.168 | 0.168 | 0.081 |
| proto_smc_10_r2 | smc | 40 | -0.1 | 1.57 | +2.2 | 0.887 | 0.054 | 0.081 |
| proto_smc_10_r3 | smc | 40 | -0.1 | 1.33 | -4.3 | 0.168 | 0.168 | 0.081 |
| proto_adrc_10_r1 | adrc | 40 | +1.1 | 1.35 | +4.1 | 0.419 | 0.444 | 0.081 |
| proto_adrc_10_r2 | adrc | 40 | +1.1 | 1.25 | -9.8 | 0.444 | 0.444 | 0.081 |
| proto_adrc_10_r3 | adrc | 40 | +0.6 | 1.25 | -12.7 | 0.168 | 0.114 | 0.082 |
| fast15_pid_r1 | pid | 40 | -1.8 | 1.93 | +1.4 | 0.168 | 0.168 | 0.134 |
| fast15_smc_r1 | smc | 40 | -2.2 | 1.95 | +6.8 | 0.163 | 0.163 | 0.135 |
| fast15_adrc_r1 | adrc | 40 | -4.4 | 1.55 | -4.0 | 0.054 | 0.724 | 0.134 |
| box25_pid_r4 | pid | 7 | -1.3 | 1.70 | -10.4 | 0.271 | 0.133 | 0.083 |
| box25_smc_r3 | smc | 7 | -0.5 | 1.02 | -1.7 | 0.271 | 0.271 | 0.082 |
| box25_adrc_r4 | adrc | 7 | -1.4 | 1.32 | +35.6 | 0.143 | 0.143 | 0.081 |
| box25_pidslow_r1 | pidslow | 54 | -5.8 | 2.28 | -2.3 | 0.054 | 0.054 | 0.082 |
| box25_pidslow_r2 | pidslow | 20 | -7.8 | 2.50 | -10.0 | 0.050 | 0.050 | 0.082 |

**Post-hit yaw recovery** (lidar yaw 0.3-12 s after the hit, fitted A exp(-sigma t) sin(wd t + phi) + c; wn = sqrt(sigma^2 + wd^2), zeta = sigma / wn; fits with R2 < 0.6 excluded):

| group | wn [rad/s] | zeta | f [Hz] |
|---|---|---|---|
| pid | 1.07 [1.00 .. 1.17] (n 6) | 0.15 [0.05 .. 0.30] (n 6) | 0.169 [0.153 .. 0.185] (n 6) |
| smc | 1.00 [0.95 .. 1.22] (n 6) | 0.16 [0.03 .. 0.43] (n 6) | 0.158 [0.148 .. 0.191] (n 6) |
| adrc | 0.89 [0.69 .. 0.96] (n 6) | 0.38 [0.27 .. 0.78] (n 6) | 0.133 [0.070 .. 0.146] (n 6) |
| pidslow | 0.67 [0.60 .. 0.71] (n 3) | 0.50 [0.25 .. 0.57] (n 3) | 0.097 [0.078 .. 0.104] (n 3) |

## Answers (plain)

1. **y steps on hardware.** Tuned PID: wn 1.1 rad/s (design 1.0) but zeta about 0.25 (design 0.8): overshoot 25 % out, 79 % back (median); the design-plant model gives < 1 %. Baseline PID (same lateral law) the same.
   SMC wn 1.1, zeta 0.64; ADRC wn 0.26 (design 0.226), overshoot 10 % / 0 %. The "about 120 %" is one step (proto_pidbase_10_r1, the step landed on a lateral burst); single steps have SNR 3-8 (10 mm against 1.3-3.2 mm of
   lateral noise) and fit R2 0.5-0.9, so per-run numbers scatter; the per-controller medians are the usable result. Back steps overshoot more than out steps for PID / SMC in every run (direction asymmetry, not explained).
2. **Identified plant against the design plant.** Yaw-rate gain k about 0.66 (skid-steer slip: the robot turns at two thirds of the commanded rate) and about 0.4 s of lag (design: k 1, 0.09 s lag + 0.08 s dead time); kinematic gain g about 1.3.
   With it, the simplified lateral model predicts for the tuned PID overshoot 23 %, zeta 0.43, **lateral Ms 1.9-2.1 instead of 1.31 (design nominal; Simulink 1.40 worst case)**; SMC 1.6-1.9, ADRC 1.7, pidslow 1.12. Crossover: PID 1.2, SMC 1.2-1.3, ADRC 0.36, pidslow 0.32 rad/s.
   This explains about half of the PID's lost damping; the hardware zeta (0.25) is lower still (estimator / lidar timing, passive yaw dynamics on the belt, not modelled). **The common-Ms premise therefore holds for the longitudinal loop only; on hardware
   the lateral loops of PID, SMC and ADRC sit near Ms 1.6-2.1, pidslow near 1.1.** Treat the sim lateral numbers (and the 12 % y-step overshoot) as design values, not predictions.
3. **Steady lateral behaviour.** PID and SMC show the same lightly damped lateral mode at 0.163-0.168 Hz (about 1.05 rad/s) in y and yaw at 1.0 and 1.5 km/h (not a belt harmonic: one revolution is 0.081 / 0.134 Hz), consistent with their y steps.
   Post-hit yaw recovery: PID / SMC wn about 1.0 rad/s, zeta about 0.15; ADRC wn about 0.9, zeta about 0.4; pidslow wn about 0.67, zeta about 0.5. pidslow in its quiet windows (54 s / 20 s before the first box): peak 0.050-0.054 Hz, offset -5.8 / -7.8 mm.
   ADRC: 0.42-0.44 Hz in two 1.0 km/h runs (small: y std 1.3 mm; not predicted by the model, unexplained), 0.054 Hz at 1.5 km/h.
4. **Is pidslow's hardware lateral behaviour close to ADRC's?** By design yes (the same poles without the ESO), and with the identified plant the model gives nearly the same bandwidth (crossover 0.32 against 0.36 rad/s; zeta 0.71 / 0.82) but a different robustness (Ms 1.12 against 1.74: the ESO).
   In the data both command so little (w_cmd std 0.5-1.3 mrad/s against 6-18 mrad/s of measured yaw rate) that their yaw motion is driven by the belt and the boxes, not by the controller: the closed-loop bandwidth cannot be measured from these runs.
   **The 0.155 Hz "burst frequency" of pidslow is a quick-look artefact:** its steady window spans both box hits; in the quiet windows pidslow peaks at 0.05 Hz like ADRC at 1.5 km/h (0.054 Hz), not at the PID's 0.168 Hz (flag: quick-look burst
   frequencies of box runs are contaminated by the drops).

**Decision.** Existing data are **consistent with, but do not demonstrate,** "pidslow matches ADRC's lateral bandwidth": there is no hardware y step for pidslow and its lateral motion in the box runs is not command-driven.
**One pidslow protocol run with the y step is needed** to state it as a measured result (about 7 min; with the 10 mm step's SNR of about 6, a second pidslow run would make the wn / zeta estimate usable, as for ADRC).
Independently of that run, the paper should report the lateral loop as **not at equal Ms on hardware** (identified plant: PID / SMC / ADRC 1.6-2.1).
