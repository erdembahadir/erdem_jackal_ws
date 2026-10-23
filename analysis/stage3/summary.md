# Stage 3 – FF_ONLY vs PID (headless sim, 132 runs)

11 scenarios × {ff_only, pid} × {our estimate, ground-truth "oracle" (test-only remap)} × 3 repeats, 24 s each.
Full tables (mean ± std over repeats, all metrics): `metrics_table.md`; per-run: `runs.csv`; time series: `stage3_plots.pdf`, `csv/`.
Metrics are computed from Gazebo ground truth, never from the estimate. Estops are counted per run; "left belt" = |y|>45 mm or |x|>440 mm at any time.

## Headline (RMS x / RMS y in mm, mean over 3 repeats)
| scenario | FF est | PID est | FF oracle | PID oracle |
|---|---|---|---|---|
| belt 0.3, 0 % | 126 / 0.3 | 7.7 / 1.1 | 19.8 / 0.1 | 0.8 / 0.0 |
| belt 0.5, 0 % | 161 / 0.9 | 40 / 1.3 | 33 / 0.2 | 1.3 / 0.0 |
| belt 0.8, 0 % | 362 / 1.1 | 134 / 2.2 | 53 / 0.5 | 2.1 / 0.0 |
| belt 0.3, 6 % | 91 / 13.8 | 22 / 1.2 | 159 / 12.8 | 0.4 / 0.0 |
| belt 0.5, 6 % | 131 / 20 | 13 / 2.8 | 295 / 28 | 0.2 / 0.1 |
| belt 0.8, 6 % | 502 / 33 | 22 / 4.9 | 556 / 37 | 0.3 / 0.3 |
| step 0.3→0.8 | 173 / 0.9 | 26 / 2.9 | 48 / 0.4 | 3.8 / 0.0 |
| step 0.8→0.3 | 151 / 2.2 | 36 / 3.1 | 29 / 0.4 | 4.0 / 0.0 |
| stop 0.8→0 | 378 / 1.0 | 39 / 3.9 | 22 / 0.3 | 5.4 / 0.0 |
| push lateral | 165 / 12.7 | 54 / 12.5 | 33 / 12.5 | 1.3 / 5.2 |
| push longitudinal | 153 / 4.5 | 8.5 / 1.7 | 16 / 4.5 | 4.3 / 0.0 |

## Where FF_ONLY fails, and why
* It is open loop in position: x' = v − v_b, so any v_b error (belt ramp, estimate bias/lag) integrates into position with no restoring force. With the true v_b it still drifts 20–50 mm on flat ground (belt-speed vs. wheel-speed scale error, steps), and
  the drift is uncorrected. With the estimate, v_b noise/outages make x a random walk: 125–360 mm RMS.
* On a 6 % incline the robot sags and slips (gravity load, wheel/belt slip), a systematic v mismatch plus a yaw/lateral walk: with oracle v_b the robot left the belt in 4 of 6 runs at 0.5–0.8 m/s, with estimate also in 4 of 6; y reaches 30–45 mm.
* It cannot reject pushes (no stiffness): the displacement just persists (x 150+ mm, y 12 mm), and there is no lateral control at all (w=0), so any yaw/lateral disturbance stays.
* Steps and stop: the belt dynamics are not matched by the commanded profile, so each change leaves a lasting position offset; the 0.8→0 stop is the worst.

## PID: what works
* With oracle input: ≤ 5 mm RMS x and ≤ 0.3 mm y in every steady/step/stop case, including 6 % at 0.8 m/s, and 0 estops. Pushes recover in about 1–2 s.
* With our estimate: 8–40 mm RMS x in the 0 % steady cases, 13–22 mm at 6 %, y mostly 1–5 mm; no run left the belt.

## PID weak spots
1. **Estimator-limited, not controller-limited.** The estimate vs oracle gap (e.g. 0.5 m/s flat: 40 vs 1.3 mm) is the estimator: ~9 mm own RMS error, lidar outages up to ~2.5 s sim time (software-rendered lidar stalls, RTF ≈ 0.6) during which the supervisor holds the last v_b and, after 0.5 s, estops. Single outage runs dominate the large stds (e.g. belt 0.8 flat: 134 ± 196 mm). Estop events: 8 of 33 PID/estimate runs; after an estop the belt ramps down and the robot is stationary, so those runs are not "left belt" but are not successes either.
2. **Steps and stop**: max |x| 110–140 mm and 6–13 s to settle within 10 mm with the estimate (v_b EKF convergence is the limit, ~σ_vb_walk trade-off from the time-varying study); with oracle 16 mm peak and ~1.3 s. Peak excursions come close to the 44 cm belt limit when combined with an outage.
3. **Lateral pushes**: y peaks 19–26 mm and stays high 1–2 s; with the low-speed schedule and ωn=1.5 the lateral loop is slow at 0.5 m/s (gain ωn²/v_b), and the push also yaws the robot (0.5° RMS). Close to the 30 mm warn level, 40 mm estop level is only 14 mm away.
4. **Low speed (stop, <0.25 m/s)**: only yaw is held; lateral position is uncontrolled while stopped (y 3.9 mm RMS with estimate – drift only, small in sim).
5. **Saturation**: 0.8 m/s flat showed 30 % saturated time in the worst repeat (estimate), caused by integrator wind-up recovery after an outage; back-calculation limits but doesn't remove it.
6. Control effort is low (RMS dv/dt 0.03–0.33 m/s², dw/dt ≤ 0.17 rad/s²); highest for step/stop.

## Caveats
* Sim lidar stalls (not present on the real robot with a real lidar) inflate estimate-input variance; repeats were kept, not filtered.
* Eight runs initially froze (robot stationary, estop re-triggered by the supervisor reset before the robot teleport); fixed in the runner (reset after EKF reset + valid estimate) and re-run. Invalid runs are not in the data.
* PUSH_FORCE 120 N × 0.1 s identical for all controllers.
