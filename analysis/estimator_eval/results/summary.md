# Source-voxel choice: offline evidence

Data: `~/erdem_jackal_data/sim_bags/` (sweep 3.6 GB: 54 poses, x0 +- 0.10 m in x and +- 0.03 m in y in 5 mm steps, 3 s each, belt stopped, controller off; `run_steady` and `run_step`: closed-loop PID, steady 0.5 and step 0.3 -> 0.8, recorded online).
Replay: real `lidar_localizer` + `treadmill_ekf` on the bags at 2x, no Gazebo, 7 variants. Machine for all timings below: Intel i9-14900HX, 32 threads (the PC, not the robot). Details: `sweep.md`, `run_steady.md`, `run_step.md`, `run_steady_dense.md`, `sweep_bias.pdf`.

## Bias vs position (sweep; ICP minus ground truth, mm)
| variant | x: peak bias | x: RMS of bias curve | x: per-scan noise (std) | y: peak bias | y: RMS of bias curve | latency mean / p95 / max [ms] (sweep) |
|---|---|---|---|---|---|---|
| plain 0.02 | **1.9** | 0.9 | 0.40 | 1.0 | 0.5 | 21.1 / 27.1 / 39.4 |
| plain 0.025 | 2.4 | 1.3 | 0.37 | 1.6 | 1.0 | 18.5 / 23.0 / 28.7 (steady bag) |
| plain 0.03 | 3.1 | 1.8 | 0.44 | 1.2 | 0.6 | 15.8 / 21.1 / 23.0 (steady bag) |
| plain 0.04 | 5.4 | 3.5 | 0.53 | 2.0 | 0.8 | 10.9 / 15.0 / 37.5 |
| plain 0.08 | 9.5 | 7.1 | 0.41 | 12.6 | 5.6 | 3.9 / 5.9 / 12.9 |
| dithered 0.04 | 2.3 | 1.1 | **3.47** | 1.0 | 0.6 | 13.6 / 19.0 / 39.8 |
| dithered 0.08 | 4.5 | 1.9 | **6.97** | 5.8 | 3.3 | 4.5 / 6.9 / 12.7 |
The bias is a sinusoid in the position with period = leaf; its amplitude falls with the leaf (9.5 -> 5.4 -> 1.9 mm). Dithering removes most of the bias but turns it into white per-scan noise (3.5 mm at 0.04, 7 mm at 0.08), larger than the bias it removes: not useful.

## Closed loop (recorded motion; error vs ground truth in the runner's metric window, EKF x bias / std / RMS, mm)
| variant | steady 0.5 flat | step 0.3 -> 0.8 |
|---|---|---|
| plain 0.02 | +0.1 / 0.7 / **0.7** | +1.6 / 5.7 / **5.9** |
| plain 0.03 | -0.2 / 1.2 / 1.2 | +0.8 / 5.6 / 5.6 |
| plain 0.04 | -3.3 / 2.9 / 4.4 | -0.5 / 6.8 / 6.8 |
| plain 0.08 | -6.5 / 1.3 / 6.6 | -5.5 / 7.0 / 8.9 |
| dithered 0.04 | +0.2 / 4.4 / 4.4 | +0.8 / 6.7 / 6.7 |
| dithered 0.08 | +0.4 / 8.7 / 8.7 | +0.7 / 9.5 / 9.5 |
(The step error is dominated by the dynamics of the belt-speed change; the bias term is what the leaf changes.)

## Timing and real-sized scans
Real XT32 scans are ~128k points against ~64k in the sim. Proxy on the PC (`run_steady_dense`: each scan merged with the previous one, ~2x raw points, static robot): latency mean / p95 / max, ms:
plain 0.02 **32.9 / 42.4 / 48.7** (source points 14.5k), 0.03 18.8 / 25.1 / 30.7, 0.04 13.5 / 17.8 / 22.2, 0.08 4.9 / 6.7 / 8.6 (1x scans at 0.02: 23.5 / 30.2 / 36.4). Registration alone is half of it.
Scaling only: the robot's CPU is unknown and was **not reachable** (192.168.1.4: no route / ARP failed, not in Tailscale, retried over ~1 h), so item 3 is not done: `robot_timing.sh` is ready (sync the estimator + msgs packages, build with nice, run on a real bag, logs CPU of the other processes with `top`).

## Recommendation
* **plain 0.02** is the only setting with bias < 2 mm (peak 1.9 mm x, 1.0 mm y; EKF closed-loop bias +0.1 mm) and the lowest noise. On this PC its p95 is 27-31 ms (42 ms with real-sized scans), max <= 49 ms, i.e. it meets p95 < 50 ms with little margin: **it is only acceptable if the robot's CPU is at least about as fast as ~1/1.2 of this PC** for this workload, which has to be measured.
* If the robot is slower: **plain 0.03** (bias peak 3.1 mm, curve RMS 1.8 mm, EKF bias -0.2 / +0.8 mm, latency 16-19 ms, p95 21-25 ms) costs 1.2 mm more bias for ~45 % less time; 0.04 and above are not acceptable (bias 3.5-7 mm RMS).
* Dithering: no.
* The yaml default currently carries 0.02 from the previous investigation; it is not changed here.

## One closed-loop confirmation (0.02, `../baseline_v1/confirm_voxel/`)
PID estimate, steady 0.5 flat: RMS x 6.6 / 7.0 / 6.9 mm, estimator RMS error 0.7 mm (offline prediction 0.7); step 0.3 -> 0.8: RMS x 24.4 / 23.7 / 23.5 mm, estimator error 4.2-4.6 mm (offline 5.9); RMS y 0.47 / 0.55 mm; 240 scans, 0 holds, RTF 0.69-0.73 (same as fix2_voxel: 6.5 / 24.2 mm).
