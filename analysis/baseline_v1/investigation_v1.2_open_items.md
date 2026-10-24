# Investigation of the v1.2 open items

## 1. Frame consistency (`frame_check/frame_conventions.md`)
x0 enters exactly once at each place (runner placement, reference capture `target_x`, controller `setpoint.x`, ground-truth metrics) and nowhere else; the treadmill frame origin is the belt centre. Measured with the robot passive
(`frame_check/frame_check.py`): ground truth is exactly x0 after the teleport and stays there; the reference is taught there. Two metric bugs were found earlier (est_rms and left_belt, fixed in the v1.2 quick check). No frame error.

## 2. PID-estimate x increase = estimate bias, not a frame or placement error (`frame_check/bias_split_pid_estimate.md`)
Per-run bias and std of the robot error (ground truth minus setpoint) in the metric window. Steady 0.3 flat: v1 bias -7.1 mm, std 3.3 (RMS 7.8); v1.2 bias +10.9, std 3.7 (RMS 11.5). The estimate error bias is +8.9 mm (v1) and -8.9 mm (v1.2), std 0.3 mm,
the same in all runs of a set (spread between repeats 0.1 mm). The controller holds the estimate at setpoint + 1.8 mm in both, so robot bias = -(estimate bias) + 1.8-2.0: |7.1| -> |10.9|. The robot error std did not increase (v1.2 vs v1: 3.7 / 5.0 / 6.4 vs 3.3 / 7.3 / 10.4 at 0.3 / 0.5 / 0.8 m/s).
The bias magnitude is the same at x = 0 and x0, its sign flips: it is not x0 and not the placement (placement error is 0).
Root cause: the registration bias depends on where the taught pose falls on the **source voxel grid** (0.08 m, fixed to the robot): `frame_check/displacement_scan_results.md` (sinusoidal error in the robot position, period = leaf, amplitude 9 mm at 0.08, 4.5 mm at 0.04, < 1 mm at 0.02; ICP pose = EKF pose, so it is the registration, not the EKF).

## 3. The 28 FF_ONLY-estimate x0-guard discards = robot not at x0 (placement), not an estimator problem
Reproduced (`guard_repro/health.log`): in every failure the ground truth is as far from x0 as the estimate (e.g. estimate 0.159, ground truth 0.150, x0 0.030; difference = the 8 mm registration bias). During setup (belt ramp-down, teleport, 2 s wait, EKF reset) the FF_ONLY controller was
still on the estimate input and drove the robot with the previous run's stale belt-speed estimate (~50-150 mm). A sim restart zeroes that state, which is why the retry passed. The same happened silently in v1 / v1.1: FF_ONLY-estimate runs started 45-97 mm ahead of the setpoint
(initial ground-truth x error, steady 0.5: v1 +58 mm, v1.1 +66, v1.2 +1), so the v1 / v1.1 FF_ONLY-estimate rows are distorted (RMS x steady 0.5: v1 99.6, v1.1 101, v1.2 181 mm); the v1.2 rows are clean (only runs that started at x0 were kept).

## 4. Fixes (one at a time, quick checks: FF_ONLY estimate + PID estimate, flat steady and step rows, 3 repeats = 30 runs each)
* **Fix 1: setup on the oracle input** (`eval_stage3.py`): own input selected only when the robot stands at x0 and the estimate is valid; also a ground-truth check at x0. `fix1_setup/`: 0 guard failures, 0 restarts, initial x error -1..+2 mm (FF_ONLY) / 7-8 mm (PID); FF_ONLY rows equal v1.2 (clean), PID RMS x unchanged (11.8 / 13.6 / 14.5, as expected: the bias is untouched).
* **Fix 2: `source_voxel` 0.08 -> 0.02** (`estimator.yaml`): `fix2_voxel/`: estimator RMS error x 9.0 -> 2.1 mm, PID-estimate RMS x 4.2 / 6.4 / 9.8 mm steady (v1 7.8 / 9.1 / 11.2, v1.2 11.5 / 12.9 / 14.6), step 0.3->0.8 24.1 (v1 19.1, v1.2 27.7), step 0.8->0.3 27.1 (v1 25.7, v1.2 26.8); FF_ONLY estimate unchanged within the spread of v1.2 (4 of 5 rows);
  RTF 0.76, 240 scans, 0 holds. Cost: lidar processing 2.9 -> 24.8 ms, latency 7 -> 46 ms per scan at 10 Hz on this 32-core machine; 0.04 would halve the bias (4.5 mm) at 10.6 ms. Needs a decision for the real robot's computer.

## 5. Runner health
RTF limit is now 0.8 x the median of the previous healthy runs at the same incline in this sim session (absolute floor 0.3 until 3 runs are in); exercised logically only, not on an incline matrix. Also: the managed runner removes the Fast DDS shared-memory segments no process uses after each sim stop
(172 had piled up after ~45 SIGKILLed sessions; discovery became flaky: two sessions in a row failed with "speed target"), and a rare sim start where `/treadmill/state` never appears is still handled only by the restart.

The full matrix was not rerun: v1.2 stays as tagged. Both fixes change numbers (FF_ONLY-estimate rows of v1 / v1.1 are not comparable; PID-estimate x drops below v1), so a v1.3 matrix would be the next step once the `source_voxel` choice is made.
