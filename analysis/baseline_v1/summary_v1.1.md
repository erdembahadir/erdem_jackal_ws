# PID baseline v1.1 (tag `pid-baseline-v1.1`): timing fixes

Change vs `pid-baseline-v1`: controller, supervisor, EKF and localizer loops run on the node clock (`create_timer`) instead of wall timers; `dt <= 0` is
skipped with the last time always updated; clock-jump callbacks (+-0.5 s) in all four nodes; supervisor acceleration clamp fixed; localizer compares
message stamps with the node clock. Unit tests: `erdem_treadmill_control/test/test_cycle_clock.cpp`, `test_clock_handling.py`.

Re-measured: PID on the estimate, 11 scenarios x 3 repeats (`timing_fix/csv/*.json`, comparison `timing_fix_vs_v1.md`). **Not** re-measured: FF_ONLY rows and
all oracle rows; they are still the v1 numbers (`matrix/`), taken with the wall-timer nodes. Full-rate data: `~/erdem_jackal_data/baseline_v1/timing_fix/`.
The 33rd run (steady 0.8 / 6 %, repeat 3) was taken in a second sim session after a network blip (DDS multicast errors) hung the first session.

Result: not within the repeat spread everywhere, hence v1.1. Controller cycles now have a constant sim-time period (median dt 0.0200 s, no repeated sim time in 39.6k cycles).
* RMS x is 1-6 mm higher in 8 of 11 scenarios (steady 0.5 flat 9.1 -> 10.4, steady 0.8 flat 11.2 -> 13.6, step 0.3->0.8 19.1 -> 25.4, step 0.8->0.3 25.7 -> 29.9, stop 34.0 -> 37.8, push lateral 9.5 -> 11.2 mm); max x up to +26 mm (step 0.3->0.8: 82 -> 108 mm).
* RMS y on the 6 % incline is much lower (2.5 / 3.5 / 4.8 mm -> 0.3 / 0.4 / 0.7 mm), back to the Stage 3c level.
* Holds: 1 in 33 runs (v1: 0); estops 0; no clock jump occurred in any run.
