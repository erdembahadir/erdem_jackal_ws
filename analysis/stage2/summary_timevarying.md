# Stage 2: time-varying belt speed (DP analogy: a varying current)

Same estimator, headless sim, same metrics as `summary.md`; the belt interface ramps at 0.5 m/s^2, so a 0.3 -> 0.8 m/s
"step" takes 1 s and a stop from 0.8 m/s 1.6 s. Truth = the interface's ramped speed (evaluation only; the estimator never reads
it, see the Project framing section in the README). The robot is driven with the true belt speed (plus the usual
perturbations and the slow trim) so it stays roughly in place; the reference was taught with the belt stopped.
Profiles: `step 0.3 -> 0.8` and `step 0.8 -> 0.3` (command at t = 5 s), `ramp 0.3 -> 0.8` (from t = 3 s to 13 s),
`stop 0.8 -> 0` (t = 5 s). Per-run data in `csv/tv_*`, plots in `stage2_timevarying_plots.pdf`, all tables for
every `sigma_vb_walk` in `timevarying_tables.md`.

Convergence = first time after which |v_b - truth| < 0.05 m/s for at least 1 s. "From command" includes the belt's own
ramp (1 s for the steps, 1.6 s for the stop), so the estimator's lag is the "from truth settled" number.
Peak errors are taken while the estimate is `valid` (lidar update < 0.3 s old); outages are reported separately
because the simulator's software-rendered lidar sometimes stalls for 0.5-2.5 s (see below).

## Results with the default `sigma_vb_walk` = 0.05 (before tuning, clean repeat run)
| scenario | conv. from command [s] | conv. from truth settled [s] | peak v_b err [m/s] | peak x err [mm] | peak y err [mm] | peak yaw [deg] |
|---|---|---|---|---|---|---|
| step 0.3 -> 0.8 | 1.5 | 0.33 | 0.26 | 59 | 5 | 0.3 |
| step 0.8 -> 0.3 | 1.3 | 0.32 | 0.22 | 42 | 4 | 0.3 |
| ramp 0.3 -> 0.8 (10 s) | 0 (never leaves the band) | 0 | 0.049 (the lag while following the ramp) | 20 | 6 | 0.2 |
| stop 0.8 -> 0 | 1.9 | 0.32 | 0.22 | 46 | 4 | 0.1 |

The peak v_b error of about 0.2 m/s is mostly the belt's own 0.5 m/s^2 ramp running ahead of the estimate; the
transient pose error peak is 40-60 mm in x (the robot's wheels still run at the old belt speed until the lidar and the
EKF catch up), and 5 mm in y.

## Tuning the v_b random-walk noise `sigma_vb_walk` [m/s per sqrt(s)]
| sigma_vb_walk | mean conv. after truth settled [s] | median peak x [mm] | mean peak v_b err [m/s] | steady v_b RMSE [mm/s] | mean NEES | longest lidar gap in the steps [s] |
|---|---|---|---|---|---|---|
| 0.02 | 2.7 | 137 | 0.36 | 5.8 | 27 | 2.3 |
| 0.05 | 1.1 (0.32 in the clean repeat) | 73 (46) | 0.25 (0.24) | 8.1 (10.8) | 5.9 (2.2) | 2.5 (0.4) |
| **0.1** | **0.15 (0.14)** | **32 (23)** | **0.20 (0.17)** | **10.7 (12.3)** | **1.8 (1.8)** | 0.4 (0.5) |
| 0.2 | 0.17 | 37 | 0.19 | 12.7 | 1.3 | 0.5 |

(Values in brackets are an independent repeat, `repeat/`. The first sweep was confounded by random lidar stalls: the 0.02 and 0.05 runs
happened to hit 2-2.5 s lidar gaps during a step, which is why their transients and NEES look worse than the clean repeat of 0.05.)

**Trade-off.** `sigma_vb_walk` is how fast the filter lets v_b drift between lidar updates. Small values trust the
current v_b: the estimate is smooth (steady error 6 mm/s) but when the belt speed changes it takes seconds for the lidar
position residuals to move v_b, the position error grows while the wheels run at the new speed against the old v_b,
and the covariance becomes overconfident (NEES 27). Large values follow a change within a lidar update or two but pass
the wheel-speed and lidar noise into v_b (13 mm/s at 0.2), and above 0.1 the gain is gone: the transient is already limited
by the belt's own 0.5 m/s^2 ramp and the 10 Hz lidar rate. 0.1 is the knee: convergence 0.15 s after the truth
settles, peak x error 23-32 mm, NEES 1.8, at the price of about 12 mm/s steady v_b noise (it was 10 mm/s with 0.05, and
about 9 mm/s in the Stage 2 table with the old default). The default in `estimator.yaml` is now 0.1; it can be changed at
runtime with `ros2 param set /treadmill_ekf sigma_vb_walk X`.

## Limits
* Lidar outage plus a belt change is the weak case. During a 2.2 s simulator stall right at the stop (0.8 -> 0) the estimate
  stayed at v_b = 0.56 m/s while the wheels slowed down and the position drifted by 1 m before the lidar came back, with
  `valid` correctly false after 0.3 s. A controller must treat `valid = false` as "stop actively using the position".
  Real lidars do not stall like this, but the property is general: v_b can only be corrected by the lidar.
* Convergence numbers depend on the lidar rate (10 Hz) and the belt acceleration (0.5 m/s^2); a real treadmill may
  change speed faster or slower.
