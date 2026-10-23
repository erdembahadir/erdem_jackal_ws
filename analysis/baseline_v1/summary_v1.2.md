# PID baseline v1.2 (tag `pid-baseline-v1.2`)

Final build for all later comparisons. All 132 runs (11 scenarios x {FF_ONLY, PID} x {estimate, oracle} x 3 repeats) were taken once on it, at the setpoint x0 = +0.03 m,
in the isolated sim (LOCALHOST, domain 42), under the health-checked runner. Per-run json: `v1.2/csv/`; full-rate data (not in git): `~/erdem_jackal_data/baseline_v1/v1.2/`.
Tables: `baseline_table_v1.2.md`, `estimation_cost_v1.2.md` (estimate minus oracle), `baseline_plots_v1.2.pdf`, `runs_v1.2.csv`; comparisons `v1.2_vs_v1.1.md`, `v1.2_vs_v1.md`
(2 x pooled repeat std, floors 1 mm x / 0.3 mm y); forward / rearward excursions and margins `geometry/excursions_<ctrl>_<source>.md`; x0 rationale `geometry/setpoint_x0.md`.

## Changes vs v1.1
1. **Supervisor is event-driven.** Latency audit (`../latency_v1.2/latency_hops.md`): controller and supervisor timers fire at the same sim instant, the supervisor ran first and
   forwarded the *previous* command (content-based: mean 19.8 ms, 1258 of 1277 changed commands 15-25 ms late; the stamp difference, 0.3 ms, hides it). Other hops: estimate stamp -> controller 4-6 ms,
   supervisor -> twist_mux 0.2 ms, twist_mux -> platform controller update (50 Hz) 9-12 ms. Hypothesis confirmed. Now each command is filtered and forwarded on arrival; the timer is only the watchdog
   (acts when no command-driven cycle ran for 1.5 periods; the first version, 0.9 periods, kept the lag because of a phase race, `ev_supervisor_race/`). Tests: added latency < 1 ms (also in the worst phase), watchdog hold / estop.
   FF_ONLY oracle offset / belt speed: v1 71 ms, v1.1 89 ms, **v1.2 68-70 ms**.
2. **Geometric supervisor limits** (warn 10 cm / estop 5 cm margin between the yaw-rotated 0.508 x 0.43 m footprint and the rear belt end (x = -0.70) / the motor hood (x = +0.70, the first obstacle in front);
   warn 15 mm / estop 5 mm to the belt side edges, 4.5 cm nominal per side) instead of |x| > 0.35 m, |y| > 0.04 m. Parameters `geometry.*`, `margins.*` in `control.yaml`.
3. **Setpoint x0 = +0.03 m** (`control.yaml` `setpoint.x` = `estimator.yaml` `target_x`): maximin of the margins to hood / belt end over the v1.1 PID-estimate runs. Place the robot at x0 before teaching (sim runner does; real robot: same, documented in `README.md`).
4. Runner: health check per run (scans 240, real-time factor >= 0.6, no lidar-outage / watchdog hold), failing run discarded + sim restart + re-queue (kept and flagged after 2 failures), restart every 30 runs, log `v1.2/health.log`;
   `est_rms_*` and `left_belt` use the absolute x (they were off by x0 in the quick check).

## Excursions and margins (PID, estimate; ground truth, belt on, x0 = +0.03)
Worst forward 122 mm (stop 0.8 -> 0), worst rearward 150 mm (push lateral: start-up drag). Minimum margin to the hood **294 mm**, to the rear belt end **326 mm** (never below the 10 cm rule).
Per scenario: `geometry/excursions_pid_estimate.md` (also the other three rows; FF_ONLY on the 6 % incline leaves the belt: margin to the belt end -123 mm (estimate) / -276 mm (oracle), 12 lateral-limit estops as in v1).
ICP at x0 vs x = 0 (`geometry/icp_at_pose.md`): fitness 22 mm, inliers >= 1100, rejected scans and Hessian eigenvalues per inlier (1.7 / 228 / 822) unchanged: no degeneracy at the new pose.

## Results
* Holds 0 in 132 runs; estops 12 (FF_ONLY, 6 % incline, 0.5 / 0.8 m/s, lateral limit; estimate and oracle alike).
* PID oracle: within the spread of v1 in 11 of 11 scenarios. FF_ONLY oracle: 6 of 11 vs v1 (x within 1.5 mm elsewhere), 0 of 11 vs v1.1.
* PID estimate at x0: RMS x 11.5 / 12.9 / 14.6 mm flat steady (v1 7.8 / 9.1 / 11.2, v1.1 7.8 / 10.4 / 13.6), step 0.3 -> 0.8 27.7 (v1 19.1, v1.1 25.4), step 0.8 -> 0.3 26.8, stop 35.1 mm; matches v1 in 0 of 11 scenarios
  (flat rows +3.5 mm; steps / stop within a few mm), v1.1 in 0 of 11. RMS y on the 6 % incline 0.5-0.6 mm (v1 2.5-4.8). Estimator RMS error x unchanged 8.7-9.2 mm. PID estimation cost: +10.8 to +14.3 mm RMS x steady, +22 to +29 mm steps / stop.
  The flat-row increase is not explained here (the estimator error is the same at x = 0 and x0, quick check `x0_check/` vs `x0_zero_ref/`). The elevated y RMS of the earlier quick check at x = 0 (`ev_fix/`, 0.6-2.4 mm) did not recur in this matrix (0.4-1.3 mm flat, 0.5 mm steps); its step 0.3 -> 0.8 x deviation (27.7 mm) did.

## Runner health in this matrix
44 sim sessions, 43 discards in `v1.2/health.log`: 31 x0 guard (estimate more than 3 cm from x0 after placing + EKF reset; 28 of them FF_ONLY on the estimate, cause not found, each retried successfully after a restart),
12 real-time factor < 0.6 (all on the 6 % incline; RTF there is 0.54-0.64, mean 0.72). 5 runs kept and flagged `health_failed` after 3 failures: all RTF only (0.54-0.58), 240 scans, no holds. All 132 kept runs: 240-241 scans.
Open: threshold 0.6 is too strict for the incline; the post-reset estimate offset in FF_ONLY estimate runs.
