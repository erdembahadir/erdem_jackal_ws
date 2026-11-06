# Lab results, 2 Nov 2026

Robot j100-0948 on the 28 Oct control and estimator code; only `erdem_treadmill_tools` was synced. Robot on Wi-Fi `lab-router` during the runs. ZED body tracking on for all runs except `ab_bt_off`. Bags: `docs/bag_archive.md`; all 84 files of the robot's list match the PC copies.

Scripts and full outputs: `analysis/lab_20261102/` (`<script>.py`, `<script>.txt`), figures in `figures/`. x, y, yaw are from the lidar pose unless stated. Wander: 1 s moving average of the 10 Hz pose. Drift: distance of the 1 s average from its first-2 s mean.

Tags: [measured, one run], [measured, n runs], [inferred] (derived, not measured directly), [from the session notes].

## Open points in the records

1. **E-stop state, L1 and A/B runs.** E-stop off, control stack not running, no velocity commands; wheels < 0.3 mm/s. The robot e-stop was not pressed (`platform/emergency_stop` false throughout, L1: 284 of 284; confirmed by the operator), so the e-stop precondition of `LAB_20261102.md` was not followed.
2. **D1 floor type.** Laminate flooring with a marble look (operator's description, not confirmed). The changelog line on the robot still holds the template text, so this description is kept in the docs only.
3. **G2c belt-start peak.** `lab_results_20261028.md` gives "about -57 mm" for G2c. This analysis gets -64.3 mm from the lidar and -61.7 mm from the estimate. The 28 Oct method is not saved, so the difference is not reconciled; only numbers from the one script are compared below.

## L1, `run_20261102_161823_l1`

284.6 s, belt stopped, levelling profile, e-stop off, control stack not running, no velocity commands; wheels < 0.3 mm/s (0.00 mm/s in this run), 2506 poses over 250.6 s after the capture.

G0 and G1 were recorded with the e-stop on; L1 with the e-stop off and zero commands.

| | G0 (28 Oct) | L1 |
|---|---|---|
| lidar x / y, std of the 1 s average [mm] | 0.53 / 0.27 | 0.55 / 0.42 |
| white-noise expectation for x [mm] | 0.06 | 0.07 |
| drift peak, estimate, 2-D [mm] (limit 2) | 1.93 | 2.07 |
| drift peak, lidar, 2-D [mm] | 1.76 | 2.03 |
| corr(x, pitch) / corr(y, roll) | -0.89 / +0.81 | -0.92 / +0.82 |
| slope x on pitch / y on roll [mm/deg] | -9.62 / +11.97 | -8.00 / +15.57 |

- Drift peak is above 2 mm on the estimate and on the lidar [measured, one run].
- Largest bin of the lidar x spectrum 0.156 Hz; 10 % of the power below 0.1 Hz, 67 % in 0.1-1 Hz, 23 % in 1-5 Hz [measured, one run].
- x_estimate against x_lidar, 1 s average: correlation +0.996, RMS difference 0.32 mm. The estimate follows the lidar [measured, one run].
- **G0's slope out of sample:** x wander std 0.548 -> 0.234 mm with the G0 slope, 0.210 mm with L1's own. y 0.416 -> 0.250 mm with the G0 slope, 0.237 mm with its own [measured, two runs]. The x slope within L1 was -5.80 in the first half and -8.49 mm/deg in the second.

**Replay with levelling frozen.** Feasible: the bag has the scans, the IMU, the estimate, the poses and `reference.pcd`. The real node was not run, because this PC's ROS environment connects to the robot's zenoh router. `l1_replay.cpp` runs the node's scan path around the same `registration.hpp`, with parameters from `estimator.yaml` and no ROS graph. Each scan is registered twice from the same guess (the bag's estimate): with the recorded levelling filter, and with g frozen at the mean accelerometer of the replay window. The reference is the one captured live, which was levelled by the live filter.

Fidelity check, replay as recorded minus the bag pose: x RMS 0.035 mm, y 0.027 mm, yaw 0.0002 deg, for 2506 of 2506 poses.

| [mm] | bag pose | replay, as recorded | replay, frozen |
|---|---|---:|---:|
| x, raw std | 0.617 | 0.618 | 0.159 |
| x, scan-to-scan noise | 0.222 | 0.222 | 0.111 |
| x, std of the 1 s average | 0.548 | 0.549 | 0.116 |
| x, white-noise expectation | 0.070 | 0.070 | 0.035 |
| x, drift peak | 1.70 | 1.68 | 0.50 |
| y, raw std | 0.472 | 0.471 | 0.256 |
| y, std of the 1 s average | 0.416 | 0.416 | 0.215 |
| y, drift peak | 1.27 | 1.26 | 0.72 |
| corr(x wander, pitch) | | -0.925 | +0.222 |
| corr(y wander, roll) | | +0.820 | +0.424 |

Share of x power, as recorded -> frozen: 0.02-0.1 Hz 9 -> 3 %, 0.1-1 Hz 62 -> 19 %, 1-5 Hz 29 -> 78 % [measured, one run, offline].

**Shows:** on this bag, with the robot at rest, most of the x wander and about half of the y wander go away when the levelling input is held constant. **Does not show:** that a frozen levelling works on a running belt or under any tilt change, because the frozen value is the mean of this same run and no tilt changed. It also does not show whether the pitch variation is sensor noise or real tilt. Frozen wander remains above white noise (0.116 against 0.035 mm), and a residual correlation with the levelling remains. One bag.

## D1, `run_20261102_164226_d1`

268.8 s, lab floor: laminate flooring with a marble look (operator's description, not confirmed), ramp 0 -> ±15 mm/s at 0.25 mm/s per s, 5 s hold, 5 s rest. Each side reports one speed: front and rear of a side are identical in the bag, so per-wheel values do not exist. Encoder step 0.012 mm of wheel surface.

Threshold: mean + 5 std of |0.5 s average| at rest, on the same side (0.107 mm/s left, 0.058 mm/s right), with a fixed 0.25 mm/s in brackets as a check. Breakaway: first crossing that stays above for at least 1 s. Stop: end of the last such run on the way down. Ramp rate and averaging give about ±0.12 mm/s on each command value.

| Commanded speed [mm/s] | Breakaway, left | Breakaway, right | Stop, left | Stop, right | Breakaway - stop |
|---|---:|---:|---:|---:|---:|
| Forward | 1.08 (1.17) | 1.00 (1.20) | 0.89 (0.91) | 0.50 (0.57) | 0.19 to 0.63 |
| Reverse | 1.52 (1.54) | 1.54 (1.58) | 0.42 (0.88) | 0.43 (0.86) | 0.66 to 1.11 |

- [measured, one ramp per direction] Above 3 mm/s the wheels follow the command: slope 0.99-1.00, offset below 0.07 mm/s.
- Wheels read exactly zero before the first motion. After it, pulses up to about 0.6 mm/s appear during rests and the early reverse ramp.
- The reverse stop depends on the threshold (0.42 against 0.88 mm/s), so that hysteresis is weakly determined.

**Comparison:** `params_robot.m` has `v_db = 0.010` m/s, sourced from G1b ("commands up to ~0.01 m/s left the wheels still 83 % of the time"). D1's breakaway is 1.0-1.5 mm/s. In G1b_long today, wheels were still at commands up to 6.3 mm/s. Floor against belt, and slow ramp against a fluctuating closed-loop command, are both differences between these runs, and this data does not separate them. **Does not show:** ground motion. The bag has no lidar pose, so wheel slip cannot be seen. No claim about the belt.

## G1b_long, `run_20261102_165217_g1b_long`

Engaged 73.5 s (planned longer), all in `low_speed`, belt stopped. Bin width 0.0136 Hz; Hann main lobe about ±0.027 Hz, so about 10 cycles of a 0.13 Hz line fit in the window.

| | G1b (28 Oct, 62.7 s) | G1b_long (73.5 s) |
|---|---:|---:|
| lidar x / y, std of the 1 s average [mm] | 0.61 / 0.25 | 0.83 / 0.19 |
| drift peak, estimate, 2-D [mm] (limit 2) | 1.78 | 2.02 |
| wheels \|v\| < 1 mm/s [%] | 83.4 | 64.6 |
| wheels exactly 0 [%] | 46.6 | 39.2 |
| largest bin, lidar x [Hz, mm] | 0.128, 0.67 | 0.136, 0.80 |
| largest bin, wheel speed [Hz, mm/s] | 0.128, 0.60 | 0.136, 1.34 |
| largest bin, v_cmd [Hz, mm/s] | 0.127, 1.55 | 0.136, 2.24 |
| corr(x wander, pitch) | -0.25 | -0.11 |

- A line is present in the same place: 0.136 Hz, neighbouring bins 0.122 and 0.150 Hz also high. 0.128 Hz lies inside the main lobe, so this window cannot tell 0.128 from 0.136 Hz [measured, two runs].
- x, wheel speed and v_cmd share the frequency. Removing pitch hardly changes x wander (0.831 -> 0.826 mm), unlike L1.
- Wheel events (|v| >= 1 mm/s) come at irregular intervals of 1.1-5.5 s, not one per 7.4 s.

**Shows:** the line recurred in a second engaged run with the wheels moving. **Does not show:** its cause, or a precise frequency.

## G2c_rep and G2c_rep2 vs G2c

G2c had the e-stop wind-up at engage; today's runs did not (e-stop topic false throughout). G2c_rep has no FTMS: `treadmill/state` is empty and the PC FTMS log of that run has only a header. Its belt start and stop come from lidar and wheel speed, with mean offsets from the FTMS runs removed (start 0.17-0.40 s, stop 1.32-2.12 s) [inferred]. FTMS itself reports at 1 Hz. Steady window: belt start + 15 s to belt stop - 3 s, so lengths differ. Check: G2c on the published 40-90 s gives x RMS 1.95, y RMS 1.49, peak -6.8 mm, against 2.0, 1.5, -6.8 in the 28 Oct table.

| | G2c | G2c_rep | G2c_rep2 |
|---|---:|---:|---:|
| x error at engage [mm] | -34.5 | -2.5 | +0.0 |
| largest x, engage to belt start [mm] | +70.6 | -2.9 | +2.8 |
| belt running [s] | 69.0 | 175.7 [inferred] | 123.0 |
| belt start: x peak [mm] | -64.3 | -70.9 | -72.3 |
| peak after start [s] | 1.0 | 1.0 | 1.3 |
| last \|x\| >= 10 mm after start [s] | 4.6 | 4.5 | 5.0 |
| belt stop: x peak [mm] | +43.7 | +78.2 | +51.2 |
| steady window [s] | 51 | 158 | 105 |
| x RMS / peak [mm] | 1.94 / -6.8 | 1.60 / -5.6 | 1.76 / -6.0 |
| y RMS / peak [mm] | 1.48 / +4.7 | 1.80 / -7.6 | 3.29 / +12.0 |
| yaw RMS / peak [deg] | 0.139 / -0.43 | 0.183 / -0.86 | 0.399 / -1.43 |
| largest x bin in 1-2.5 Hz [Hz, mm] | 1.30, 0.90 | 1.30, 0.75 | 1.30, 0.74 |
| x near 1.67 Hz [mm] | 0.44 | 0.31 | 0.16 |
| v_b_hat mean / std [mm/s] | 267.2 / 5.6 | 267.4 / 5.2 | 268.9 / 4.7 |
| belt, wheels - lidar slope [mm/s] | 267.2 | 267.3 | 269.0 |
| latency, stamp to receive, p95 [ms] | 158 | 151 | 154 |
| localizer latency_ms, p95 [ms] | 54 | 48 | 49 |
| mode run [%] / switches | 100 / 0 | 100 / 0 | 100 / 0 |

- Without the wind-up, engage is clean: ±3 mm against +70.6 mm [measured, two runs against one].
- The belt-start peak did not shrink: -71 and -72 mm against -64 mm. Recovery is about the same, 4.5-5.0 s. All are inside the 10 cm abort [measured].
- Steady x RMS is 1.6-1.9 mm in all three, with a 1.30 Hz line in all three and no peak at 1.67 Hz. v_b_hat matches the reconstructed belt within 0.1 mm/s; FTMS shows 278 mm/s, as on 28 Oct.
- G2c_rep2 has larger y and yaw: y peaks above 6 mm and yaw above 0.6 deg in bursts near 90-98, 121-125 and 146-152 s. G2c_rep has them near 172 and 259-262 s; G2c's shorter window has none. Cause not examined.

**Does not show:** an improvement of steady-state tracking: windows differ, and the code is the same.

## ZED body tracking A/B

From the journal copy `~/erdem_jackal_data/zed_journal_20261102.txt` and the bag times (UTC):

| Event | Time |
|---|---|
| `ab_bt_on` bag | 16:55:50.759 - 16:57:06.152 |
| Disable call, `Stopping Body Tracking` | 16:57:12.304 |
| `ab_bt_off` bag | 16:57:35.039 - 16:58:37.655 |
| Enable call, `=== Starting Body Tracking ===` | 16:58:44.672 |
| Repeat enable calls, `already running` | 16:59:00.083, 16:59:35.953 |

**Both recordings are valid by the journal.** `ab_bt_on` ended 6.2 s before the disable. `ab_bt_off` started 22.7 s after the disable and ended 7.0 s before the enable. The journal records the service handling, not the tracking load; CPU is not in the bag.

| | Tracking on (75.4 s) | Tracking off (62.6 s) | On, first 60 s | Off, first 60 s |
|---|---:|---:|---:|---:|
| stamp to receive, p95 [ms] | 150.7 | 147.3 | 150.8 | 147.4 |
| localizer latency_ms, p95 [ms] | 46.1 | 43.3 | 46.3 | 43.4 |
| x scan-to-scan noise [mm] | 0.289 | 0.308 | 0.280 | 0.310 |
| estimate x std [mm] | 0.512 | 0.429 | 0.538 | 0.421 |
| 1 s average of x, std [mm] | 0.386 | 0.262 | 0.419 | 0.254 |
| 1 s average of x, drift peak [mm] | 1.52 | 0.83 | 1.52 | 0.83 |

[measured, one run each, on then off, no repeat, robot on the belt; both runs: e-stop off, control stack not running, no velocity commands; wheels < 0.3 mm/s]

**Does not show:** any conclusion about the 0.03-0.1 Hz wander. 63-75 s holds about 2 cycles at 0.03 Hz, and L1, a different run with tracking on, gives a 1 s average std of 0.29, 0.26, 0.34 mm in 3 consecutive 62.6 s stretches, so the run-to-run spread at this length is not known well enough to judge 0.39 against 0.26 mm. The 3 ms latency difference is measured on one pair, and order and tracking state cannot be separated.

## Summary against the earlier runs

| Quantity | Earlier | 2 Nov |
|---|---|---|
| Stationary x wander, 1 s average | G0 0.53 mm | L1 0.55 mm; 0.12 mm in the frozen replay |
| Drift peak, estimate, limit 2 mm | G0 1.93 mm | L1 2.07 mm; G1b_long 2.02 mm |
| Wheel breakaway | `v_db` 10 mm/s, from G1b | D1, floor: 1.0-1.5 mm/s |
| Line in engaged x | G1b 0.128 Hz | G1b_long 0.136 Hz, not resolved from 0.128 |
| Belt-start x peak, this script | G2c -64.3 mm | -70.9, -72.3 mm |
| Steady x RMS at 1.0 km/h | G2c 1.94 mm | 1.60, 1.76 mm |

Nothing in the report, `params_robot.m` or Simulink was changed.
