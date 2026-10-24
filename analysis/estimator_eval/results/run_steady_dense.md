# run_steady_dense

## Estimate error vs ground truth in the metric window (closed loop, recorded motion)

belt starts at 25.5 s (bag time), v0 = 0.50 m/s, window from 29.5 s

| variant | ICP x bias / std / RMS [mm] | ICP y bias / std / RMS [mm] | EKF x bias / std / RMS [mm] | EKF y bias / std / RMS [mm] | EKF yaw RMS [mrad] |
|---|---|---|---|---|---|
| plain0.02 | +0.5 / 0.8 / 1.0 | +0.3 / 0.9 / 0.9 | +0.5 / 1.0 / 1.1 | +0.2 / 0.5 / 0.5 | 1.21 |
| plain0.03 | -0.2 / 1.4 / 1.4 | -0.2 / 1.1 / 1.1 | -0.2 / 1.6 / 1.6 | -0.3 / 0.7 / 0.8 | 1.01 |
| plain0.04 | -3.9 / 3.5 / 5.2 | -0.0 / 1.0 / 1.0 | -3.9 / 3.6 / 5.3 | -0.1 / 0.5 / 0.5 | 0.97 |
| plain0.08 | -6.8 / 1.4 / 6.9 | +0.5 / 1.2 / 1.3 | -6.8 / 1.5 / 6.9 | +0.5 / 0.6 / 0.8 | 0.96 |

## Timing

| variant | scans processed / expected after the capture | source points | latency mean / p95 / max [ms] | registration mean / p95 / max [ms] | valid [%] |
|---|---|---|---|---|---|
| plain0.02 | 265 / 270 | 14472 | 32.9 / 42.4 / 48.7 | 16.4 / 24.9 / 33.2 | 100.0 |
| plain0.03 | 271 / 270 | 9180 | 18.8 / 25.1 / 30.7 | 9.0 / 14.0 / 18.1 | 100.0 |
| plain0.04 | 264 / 270 | 6134 | 13.5 / 17.8 / 22.2 | 6.1 / 9.4 / 15.1 | 100.0 |
| plain0.08 | 271 / 270 | 1889 | 4.9 / 6.7 / 8.6 | 1.7 / 2.4 / 6.1 | 100.0 |
