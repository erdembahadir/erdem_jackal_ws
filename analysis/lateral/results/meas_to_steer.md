# Measurement error to steering: |w_cmd / e_y| (17 Nov 2026)

Script `analysis/lateral/meas_to_steer.py` (reuses `LAWS`, `PLANTS`, `loop_L` of `lateral_validation.py`); table `meas_to_steer.csv` (copy `paper/data/meas_to_steer.csv`). Lidar y error as an additive error on the measured y, closed lateral loop S = 1/(1+L), belt 1 km/h, small angle, continuous controller, **no EKF** (the EKF filters the pose before the controller, so the real transfer is lower at high frequency). Laws: PID wn 1.0 / zeta 0.8, SMC (lam 0.7, K = q + kw/phi = 1.19), ADRC wc 0.2262 / wo 1.131 (the error enters only through -wc^2 e_y / b0, the ESO runs on the yaw-derived y'), PID-slow wn 0.2262 / zeta 1.0.

|w/e_y| [rad/s per m], geometric mean over the band:

| plant | law | DC | 0.1-0.3 Hz | 0.3-1 Hz | 1-3 Hz |
|---|---|---|---|---|---|
| design nominal | PID | 3.60 | 2.60 | 4.57 | 4.03 |
| | SMC | 3.00 | 1.84 | 3.71 | 3.43 |
| | ADRC | 0.184 | 0.204 | 0.202 | 0.188 |
| | PID-slow | 0.184 | 0.188 | 0.196 | 0.190 |
| identified (k 0.66, lag 0.40, g 1.28) | PID | 3.60 | 4.96 | 4.44 | 3.69 |
| | SMC | 3.00 | 3.47 | 3.76 | 3.09 |
| | ADRC | 0.184 | 0.252 | 0.186 | 0.183 |
| | PID-slow | 0.184 | 0.205 | 0.193 | 0.185 |

**Predicted fast / slow ratio in the box-impact band (0.3-3 Hz, where the hit and the lidar tilt artefact act):**
- PID / ADRC 20-24 (design 21-23, identified 20-24); PID / PID-slow 19-24;
- SMC / ADRC 16-20 (identified lag-as-dead-time up to 23); SMC / PID-slow 16-20;
- fast = mean of PID and SMC over slow = ADRC / PID-slow: about **18-22** (0.1-0.3 Hz: 11-17).
- Time domain (25 mm y pulse, 0.5 s): peak |w| 0.090 (PID) / 0.070 (SMC) against 0.0046 (ADRC, PID-slow): ratio 15-20; the peak is the instantaneous proportional term, so it follows the gain ratio.

**Against the measured 10.9 (CI 7.0-18.7, `w_cmd` peak 5 s after the hit, fast 0.084 / slow 0.008 rad/s):** the model predicts 18-22, above the median and only touching the upper end of the CI: the feed-through of the lidar error explains the sign and the order of magnitude, not the size. By magnitude: a 25 mm error would give 0.07-0.09 rad/s for the fast loops (measured 0.084: matches) but only 0.005 for the slow ones (measured 0.008): the gap is in the denominator, the slow loops carry about 1.7x more w than the y-feed-through alone (yaw error, ESO, the real plant's own response), not in the fast loops.

**Weakens:** a statement that the 10x ratio is "explained by the loop gain from the lidar error" (the predicted ratio is about twice as large as measured without the EKF; the model has no EKF smoothing, no barrier, no w_max clamp at 0.5 rad/s). The wording "predicted 18-22x without the EKF against 10.9x measured, so the lateral gain accounts for the direction and for the order of magnitude, not for the size" is supported. Use `paper/data/meas_to_steer.csv`.
