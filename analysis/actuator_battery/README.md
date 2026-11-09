# Actuator lag against battery voltage, and the floor step test (9-10 Nov 2026, read-only on existing bags)

## Does a low battery slow the actuator? No.

`battery_lag.py` fits each run the same way:
- **Model:** first order plus dead time, platform/cmd_vel → mean wheel speed (4 joints × 0.098 m), over a grid in T and tau,
  with K by least squares.
- **Window:** the bag's moving window.

Output: `battery_lag.txt`.

| Run | Task | Battery | K | tau [s] | T [s] | tau + T [s] | Fit |
|---|---|---:|---:|---:|---:|---:|---:|
| sysid_linear_steps 26 Oct 16:10 | floor steps 0.1-0.5 m/s | 26.37 V | 0.993 | 0.075 | 0.075 | 0.150 | 92.0 % |
| sysid_linear_steps 26 Oct 16:16 | floor steps | 26.48 V | 0.990 | 0.070 | 0.110 | 0.180 | 91.6 % |
| G2c 28 Oct | belt 1.0 km/h, station keeping | **21.70 V** | 1.003 | 0.025 | 0.060 | 0.085 | 98.0 % |
| G2r 28 Oct | belt | 22.68 V | 1.003 | 0.020 | 0.060 | 0.080 | 97.8 % |
| G2 28 Oct | belt | 27.46 V | 1.013 | 0.010 | 0.065 | 0.075 | 97.9 % |
| G2c repeat 2, 2 Nov | belt | 26.65 V | 1.010 | 0.030 | 0.060 | 0.090 | 96.8 % |
| G2c repeat, 2 Nov | belt | 27.13 V | 1.001 | 0.015 | 0.085 | 0.100 | 98.2 % |

**Method check:** the two step runs reproduce the MATLAB sysid fits (`sysid/sysid_fit_results_20261026.csv`, tau + T
0.15-0.18 s).

**The belt runs show no trend with the battery:** tau + T is 0.08-0.10 s from 21.7 V to 27.5 V, at the same task.

**Low battery does not explain why the robot's belt-start peak matches the slowest sysid fit:**
- The −70.5 mm robot peak (G2c repeat 2) was recorded at **26.65 V**, a healthy battery.
- On the belt the drive responds like the small-signal fit (tau + T ≈ 0.09 s), not like the slow step fits
  (0.15-0.18 s, the sysid upper corner 0.225 s).

So the larger robot peak must come from something the Simulink model does not have. Candidates, not tested:
- the belt ramp of the real console during the start;
- the localizer or estimate during the start transient;
- wheel slip at the belt start.

The OAK-D ground truth (docs/ground_truth) can separate these.

## Floor step test (lab sheet, before the belt runs)

**Recording:** sysid `linear_steps` with `step_speeds [0.05, 0.08, 0.10, 0.20]`. The tool publishes directly to the robot's
twist_mux input, not through our supervisor, so the platform's 2.0 m/s² applies, not our 1.9.

Peak wheel acceleration on 26 Oct:
- 0.1 m/s steps already reach 2.0-2.3 m/s²;
- steps toward zero reach 3.5-4.1 m/s² (the platform's 4.0 deceleration);
- the 0.05 / 0.08 m/s steps are expected near 0.7-1.1 m/s² (Δv / tau, tau 0.075 s).

**Check:** `floor_step_check.py <bag>`. The 26 Oct bags give PASS / PASS.
1. **FOPDT fit:** fit ≥ 85 %, K 0.95-1.05, tau + T ≤ 0.25 s (the barrier's T_d).
2. **Slip (coarse):** the IMU forward-acceleration integral against the wheel speed change, per step with a peak ≥ 0.8 m/s².
   Median ratio ≥ 0.75; the 26 Oct floor gave 0.82 and 0.90, and single steps scatter 0.68-1.35.
   - Wheel vs lidar speed is not available on the floor: the treadmill localizer only works on the belt, and there is no
     lidar odometry in this stack.
   - The wheel vs lidar slip check runs on the belt: quicklook, with the OAK-D belt speed.
