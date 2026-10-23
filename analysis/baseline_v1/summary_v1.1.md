# PID baseline v1.1 (tag `pid-baseline-v1.1`): complete, node-clock build

Change vs `pid-baseline-v1`: controller, supervisor, EKF and localizer loops run on the node clock (`create_timer`) instead of wall timers; `dt <= 0` is
skipped with the last time always updated; clock-jump callbacks (+-0.5 s) in all four nodes; supervisor acceleration clamp fixed; localizer compares
message stamps with the node clock. Unit tests: `erdem_treadmill_control/test/test_cycle_clock.cpp`, `test_clock_handling.py`.
The sim is now isolated from the network (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_DOMAIN_ID=42`: `sim_mode` alias, `sim.launch.py`, `run_matrix.py`).

**All 132 runs** (11 scenarios x {FF_ONLY, PID} x {estimate, oracle} x 3) are on this build; nothing is carried over from v1.
* Tables: `baseline_table_v1.1.md`, `estimation_cost_v1.1.md` (estimate minus oracle), `baseline_plots_v1.1.pdf`, `runs_v1.1.csv`; per-run json in `timing_fix/csv/`.
  Full-rate data (not in git): `~/erdem_jackal_data/baseline_v1/timing_fix/`. v1 vs v1.1, all four rows: `timing_fix_vs_v1.md`.
* Provenance: the 33 PID-estimate runs were taken earlier (pre-isolation env, see git history); the other 99 on the isolated env. In the first pass over the 99,
  the sim degraded after about an hour (lidar scans per run fell from 240 to 170-210, with lidar-outage holds). The 37 affected runs (< 240 scans) are
  kept for the record in `timing_fix_discarded/` and were re-taken in a fresh sim session. All 132 kept runs have 240 scans.
* Holds: 1 in 132 runs (steady 0.8 flat, PID estimate, repeat 3, already in the earlier 33); estops: 12, all FF_ONLY on the 6 % incline at 0.5 / 0.8 m/s, estimate and oracle alike (controller limit, as in v1).

## v1 -> v1.1 (same tolerance criterion: 2 x pooled repeat std, floors 1 mm x / 0.3 mm y)
* PID estimate: within the spread in 2 of 11 scenarios; RMS x is 1-6 mm higher elsewhere (e.g. steady 0.8 flat 11.2 -> 13.6, step 0.3->0.8 19.1 -> 25.4, stop 34.0 -> 37.8 mm).
* PID oracle: 5 of 11 within the spread.
* FF_ONLY estimate: 7 of 11 within; FF_ONLY oracle: 0 of 11 within. The FF_ONLY oracle offset is about 1.25x larger in all flat steady rows (21.5 -> 26.9, 35.2 -> 44.3, 56.9 -> 70.0 mm), i.e. a systematic latency/time-scale effect, not noise.
* Estimation cost for PID (RMS x): +7 to +31 mm flat, +12 to +13 mm on the incline; RMS y +0.3 to +1.7 mm.

## Controller rate check (`rate_check.md`)
Not explained by the rate. Measured controller period in v1 was 19.33 ms sim (about 51.7 Hz), not 16 ms, so v1 did not run at 62.5 Hz. PID estimate at 62.5 Hz vs 50 Hz (same fresh session, 3 repeats):
steady 0.8: RMS x 13.3 -> 15.8 mm (not within spread, goes the wrong way); step 0.3->0.8: 24.1 -> 26.1 mm (not within spread). Neither reproduces v1 (11.2 / 19.1 mm). Default rate unchanged (50 Hz).
Caveat: the 62.5 Hz controller was started by hand with the same parameter file (supervisor stays at 50 Hz); RMS y rose to 6-7 mm in that set, so y is confounded and only the x result is used.
