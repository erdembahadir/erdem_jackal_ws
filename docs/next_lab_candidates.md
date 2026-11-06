# Next lab: two candidates (written 6 Nov 2026)

Proposals only. No estimator or controller code or config has been changed. Tags as in the lab results: [measured], [inferred], [estimate].

## a) Levelling in the localizer: frozen or long low-pass

### Evidence

- The localizer levels each scan with roll/pitch from the accelerometer, low-passed with `gravity_filter_tau` 0.5 s (`lidar_localizer_node.cpp` `on_imu` / `level_rotation`). The registration is 3-DOF (x, y, yaw), so a tilt error cannot be absorbed by the fit and shows up as x/y error.
- L1 (2 Nov, rest, belt off), `analysis/lab_20261102/l1.txt`:
  - x wander (1 s MA std) 0.55 mm against 0.07 mm for white noise. corr(x, pitch) -0.92, corr(y, roll) +0.82, at about 0 s lag. The G0 slope removes most of it out of sample (x 0.548 -> 0.234 mm) [measured, two runs].
  - Offline replay, same scans, same guess, g frozen at the run mean: x 1 s MA std 0.549 -> 0.116 mm, drift peak 1.68 -> 0.50 mm; y 0.416 -> 0.215 mm, 1.26 -> 0.72 mm. Fidelity of the replay against the bag is 0.035 mm RMS [measured, one run, offline].
  - The low-passed pitch std is 0.070 deg against 0.036 deg expected from white accelerometer noise through the 0.5 s filter. Its spectrum (0.1-1 Hz 67 %) is the same as that of x. The sample-to-sample accelerometer noise is 0.050 m/s^2 [measured].
- Inferred from this: most of the pitch variation the filter passes on is not real tilt of the scanner. If it were, freezing the levelling would have added x wander, not removed it [inferred]. Not proven: the frozen replay still has 0.116 against 0.035 mm white, and a residual corr +0.22 with pitch.
- **Limits.** The frozen value is the mean of the same run, so it uses the future. The robot was at rest. No tilt changed. The running-belt bags (G2c_rep 50.9 MB, G2c_rep2 32.8 MB) have **no point clouds**, so nothing on a running belt can be replayed. L1, with points, is 9.5 GB for 285 s.

### On a running belt and under an incline change [inferred / estimate]

- **Belt vibration** raises the accelerometer noise. With tau 0.5 s the levelling passes more of it into x/y, so freezing or a longer tau should help *more* on the belt than at rest. Not measured: no running-belt accelerometer spectrum has been compared with L1's yet. That comparison is possible from the existing bags, since they have the IMU.
- **Horizontal acceleration reads as tilt.** The accelerometer measures specific force, so a horizontal acceleration a gives a false pitch of a/g. 0.05 m/s^2 gives 0.29 deg, which at the measured ~9.6 mm/deg slope is ~2.8 mm in x. In steady station keeping the robot hardly accelerates relative to the lab (2 mm at 0.14 Hz is ~1.5 mm/s^2, so ~0.01 deg): negligible. At belt start and stop (x excursion ~-64 to -72 mm within a few seconds, push tests) it is mm level, and with tau 0.5 s it sits **inside the x loop bandwidth** as an extra feedback path. A frozen or slow levelling removes that path.
- **Real tilt on the belt** (deck flex under load, chassis pitch from belt drag at start) would be missed by a frozen value. Size unknown.
- **Incline change.** The robot pitches with the deck and the room does not. 1 % is 0.57 deg, so with frozen levelling that is ~5 mm x bias per % at the L1/G0 slope (8-9.6 mm/deg). The z crop (levelled z -0.02 to 3.2 m) also moves: at 8 m range, 0.57 deg is 8 cm in z. The fit gets worse, and `max_fitness` 0.06 m / `min_inliers` are the limits that would reject. A long tau has a lag error instead: on the 1 %/s ramp the error grows during the ramp and then decays with tau. With tau 20 s, a 1 % step leaves ~0.57 deg decaying over ~1 min. **A pure freeze is not acceptable with incline in use.** A long tau is acceptable only if incline is held fixed during a run.

### Proposed change (staged)

1. **Parameter only, no code:** `gravity_filter_tau` 0.5 -> 5 s, with 20 s as the second option. First tested offline on L1 with the existing replay (`l1_replay.py` already reimplements the filter; add tau as an argument). Also test "frozen at the capture" (g at the moment the reference was captured, which is causal and matches how the reference was levelled) instead of the run mean.
2. **Code, later, only if 1 is not enough or incline is needed:** a complementary filter. Pitch/roll propagated by gyro x/y, corrected towards the accelerometer with a long tau, and gyro bias estimated at the reference capture (the robot is already required to be still then). It tracks incline ramps by the gyro and rejects accelerometer noise and acceleration. Risk: the residual gyro bias x tau becomes a tilt bias, e.g. 1e-4 rad/s x 20 s = 0.11 deg. The bias stability has to come from L1's gyro first.

### Risk

- A real tilt change is followed slowly or not at all, which gives an x/y bias and worse fitness, possibly invalid poses.
- The reference is levelled with the g at capture. If g at capture was itself a noisy sample (tau 0.5 s), every later scan carries that offset. That is harmless for a fixed offset, but it should be checked.
- Recording points on the robot costs ~33 MB/s of disk, and the latency effect on the localizer (definition A, limit 50 ms) is unknown. G2c_rep2 is already at p95 49.7 ms.

### Robot test

Principle: **record with points on the robot, with the live config unchanged (tau 0.5), then compare all levelling variants offline.** That way the robot run carries no new estimator risk. A live run with the new tau comes only after the offline pass.

| Step | Run | Pass | Abort |
|---|---|---|---|
| 0 | Before the lab: check free disk on the robot (>= 3x the bag size, 33 MB/s); offline L1 replay with tau 5 / 20 s and frozen-at-capture | frozen-at-capture and tau 5 s each give L1 x 1 s MA std <= 0.25 mm, drift peak <= 1.0 mm, no invalid poses | - |
| A1 | Belt 0.278 m/s, G2c profile, 3 min steady, **with points**, live tau 0.5 | recording complete; localizer latency A p95 <= 50 ms with recording on | latency A p95 > 50 ms for 10 s, any lidar reject burst >= 5, supervisor leaves `normal`, \|y\| > 25 mm, belt-start \|x\| > 100 mm, operator |
| A1 offline | replay A1 with tau 0.5 (fidelity), 5, 20, frozen-at-capture | fidelity <= 0.05 mm RMS; a variant is accepted if steady x 1 s MA std falls by >= 30 % and the belt-start interval shows no added error > 1 mm against tau 0.5 (difference of replays); fitness mean within +10 % | - |
| A2 | Only if incline will be used: robot passive (not engaged, e-stop on), belt off, incline 0 -> 1 % -> 0, 60 s at each level, with points, wheels chocked or watched | recording complete, wheel creep < 5 mm | wheel position change > 5 mm, invalid poses, operator |
| A2 offline | replay the variants across the step | after the step, x within 1 mm of its pre-step mean within 15 s; fitness < 0.04 m; no invalid poses. A frozen value is expected to fail this, which documents the limit. | - |
| A3 | Live, chosen tau, G2c profile, 3 min | steady x RMS <= G2c_rep's -10 %, belt-start peak not worse than -72 mm +10 %, no rejects, latency as A1 | as A1; revert to tau 0.5 on any abort |

## b) G2c_rep2 lateral bursts

### Evidence (`analysis/lab_20261103/rep2_bursts.txt`)

- Three bursts in the 61-166 s steady window: y up to +12.0 mm, yaw to -1.43 deg, 5-9 s long. The y and yaw spectra both peak at 0.143 Hz (period 7.0 s). G2c_rep has 2 smaller bursts (7.6 mm, 0.86 deg); G2c's 50 s window has none.
- The motion is real: lidar yaw vs the integrated gyro, corr +0.998 with the same RMS; no rejects or invalid poses; fitness only 26.0 against 25.0 mm.
- Inside/outside the bursts: w_cmd std 0.0208 / 0.0061 rad/s, wheel R-L std 8.9 / 2.9 mm/s. Supervisor `normal`, mode `run`, no `sat_w`, belt speed constant (FTMS 0.278).
- Effective track (gyro on wheel R-L): 0.768 m in rep2, 0.840 in G2c, 1.70 in rep (corr only 0.22); the geometric track is 0.376 m (`treadmill.yaml`). The ratio of ~2 is normal for skid steer. **The spread between runs is not.**
- dy/dt vs v_wheel x yaw: corr +0.74, RMS 3.27 against 1.80 mm/s. So about half of the lateral velocity is not explained by heading [measured].
- Lateral law (`controllers.cpp`): w = -2 zeta wn eyaw - wn^2 / v_sched ey, with robot wn 1.0 rad/s (0.159 Hz), zeta 0.8, ki_y 0. Model lateral margins (`treadmill_matlab/simulink/results/linear_margins.md`, EKF 0.19): crossover 1.43 rad/s, PM 50.3 deg, GM 18.5 dB. **0.143 Hz (0.90 rad/s) lies inside the lateral loop's band.** The engaged x line (G1b 0.128, G1b_long 0.136 Hz) is near the same frequency, and the x loop is also tuned to wn 1.0 [measured / inferred].

### Candidate causes and what separates them

| Candidate | Predicts | Separate with existing data | Cheap new run |
|---|---|---|---|
| **1. Lateral loop gain / phase** (a lightly damped closed-loop mode, excited by small inputs; real delay or yaw response lag lower than the model's 50 deg PM) | burst frequency follows wn; w_cmd leads yaw by the loop phase; p_yaw and p_y (both in `control_debug`) in a fixed phase relation; the same mode at lower amplitude outside bursts | w_cmd -> gyro transfer (gain, lag) from rep2 / rep / G2c, inside and outside bursts. Put the measured lag in the Simulink lateral loop and see whether the closed-loop peak falls at 0.14 Hz. Check whether the y spectrum outside bursts also peaks near 0.14 Hz. | G2c profile, 3 min each, **lateral wn 1.0 then 0.7** (parameter only). Line moves to ~0.10 Hz -> loop mode; stays at 0.143 Hz -> outside input. |
| **2. Wheel slip asymmetry** (yaw response per wheel difference changes, e.g. one side slips on the belt) | gyro / (wheel R-L) ratio changes during bursts; yaw rate departs from w_cmd while the wheels follow it | the effective-track regression and the w_cmd -> wheel and wheel -> gyro gains, split inside / outside bursts and per run (0.77 vs 1.70 m already differ). Left / right wheel speeds against v_cmd for a one-sided error. | same run as 1. Also, if allowed: belt off, robot engaged, small open-loop yaw steps (+-0.03 rad/s, 3 s) to get the effective track on the stationary belt surface. |
| **3. Belt tracking sideways** (the belt surface drifts laterally, or the belt has a periodic feature such as a seam) | lateral velocity not explained by heading (the unexplained half above); a period tied to the belt revolution; dependence on y position on the belt | dy/dt - v x yaw: its spectrum, and whether it leads the yaw (the belt pushes, the loop answers with heading). Burst start times 90.6, 121.0, 145.4 s (gaps 30.4, 24.4 s) against the belt revolution once the loop length is known. Mean y and x per run, against burst count. | 3 min with the **belt alone** at 0.278 m/s: a tape mark on the belt edge, a ruler and a phone video at the side (mm level), and a stopwatch for one revolution. No robot risk. |
| **4. Yaw estimate** (wrong or lagging yaw used by the loop; or the belt direction is not the treadmill-frame x) | lidar yaw departs from the gyro; with a fixed offset: a steady y/yaw bias, not bursts | already largely excluded: lidar yaw vs gyro corr +0.998, same RMS. Remaining check: the EKF yaw against the lidar yaw (lag), and the mean yaw in steady state (offset). | none needed beyond 1 |
| (also) **ICR offset**: the skid-steer rotation centre is not at base_link, so the yaw rate itself moves base_link sideways | residual dy/dt proportional to the gyro rate, with no lag | regress (dy/dt - v x yaw) on the gyro z: the slope is the offset in m | - |

All of the existing-data checks are offline work on the three G2c bags, with no robot needed. They should come before the new runs. If candidate 1 is confirmed, the robot test is the wn 0.7 run itself.

### Robot test (one session, G2c profile at 0.278 m/s, e-stop and supervisor as in `LAB_20261102.md`)

1. Belt alone, 3 min: video of the belt edge and the revolution time. **Pass:** the lateral drift of the belt edge is measured (any value), and the revolution time is known.
2. Robot, wn 1.0 (current), 3 min steady. This is the repeat that shows how often bursts occur; record FTMS.
3. Robot, wn 0.7, 3 min steady (config parameter, no code change; a margin check in the Simulink model before the lab).
4. Optional: belt off, engaged, open-loop yaw steps for the effective track.

**Pass (the question is answered):** the y/yaw line frequency in 3 vs 2 moves by >= 0.03 Hz (loop) or stays within 0.01 Hz (outside input), with >= 2 bursts or a clear line in each run. **Abort (any run):** \|y\| > 25 mm, \|yaw\| > 3 deg, `sat_w`, supervisor leaves `normal`, lidar rejects >= 5 in a row, or operator. Revert to wn 1.0 after 3. **Inconclusive:** no bursts and no line in either run. Then the frequency test needs a longer run, not a different one.
