# PID baseline v1 (tag `pid-baseline-v1`)

Final environment: lidar rendered on the RTX 4070 (RTF about 0.8), reliable scan QoS in the localizer, controller `dt = 0` cycles skipped,
EKF: a non-converged ICP pose is a rejected measurement (estimate.valid only drops after 0.3 s without an accepted update), chi2 gate 25
with logged rejects. Controller: PID (kp_x 1.5, ki_x 0.5, wn 1.5, zeta 0.8) with all hardening on. 11 scenarios x {FF_ONLY, PID} x {estimate, oracle} x 3 repeats = 132 runs, no failed run.

* Per-run metrics (json, git): `analysis/baseline_v1/matrix/csv/`; all runs in `runs.csv`; tables `baseline_table.md`, `estimation_cost.md`; plot `baseline_plots.pdf`.
* Full-rate recordings (csv time series, dbg, cmd, npz with lidar / estimate / supervisor / reject logs; **not in git**): `~/erdem_jackal_data/baseline_v1/matrix/csv/` (74 MB).
* Step 1 (PID estimate rows after the EKF validity change vs Stage 3c): `step1_vs_3c.md`. Timing audit: `timing_audit.md`.
* Reproduce: sim `ros2 launch erdem_treadmill_sim sim.launch.py gui:=false rviz:=false estimator:=true control:=true auto_capture:=false`, then `python3 analysis/baseline_v1/run_matrix.py` (resumable) and `python3 analysis/baseline_v1/report.py full`.

Headline: holds 0 in 132 runs; estops only for FF_ONLY on the 6 % incline at 0.5 / 0.8 m/s (the same with the oracle, i.e. a controller limit, not an estimation problem); PID estimate RMS x 7.8-34 mm
(oracle 0.1-5.8 mm), RMS y 0.2-6 mm; estimation cost for PID is +5 to +28 mm RMS x, +0.2 to +4.4 mm RMS y (see `estimation_cost.md`). Estimator error (RMS vs ground truth) is 7-9 mm in x flat, 13-14 mm on the incline.
