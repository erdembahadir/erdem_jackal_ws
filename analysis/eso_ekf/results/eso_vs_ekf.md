# ESO z2 against the residual left by the EKF belt-speed feed-forward (17 Nov 2026)

Script `analysis/eso_ekf/eso_vs_ekf.py`, table `eso_vs_ekf.csv` (copy: `paper/data/eso_vs_ekf.csv`). All 8 ADRC hardware runs of 11 / 13 Nov (protocol 1.0 km/h r1-r3, fast15 r1, rand r1 with 18 speed changes, box25 r2-r4), pooled per run over the windows [change - 2 s, change + 15 s] of every belt start / speed change (FTMS state), ADRC engaged, supervisor normal.

Definitions: the ADRC plant is x' = u_x + f with u_x = v cos(yaw) - ff (ff = EKF belt speed, low-passed 0.3 s), so z2x (`control_debug.i_x`) estimates f = ff - vb_true. Reference without the EKF: vb_ref = v_wheel cos(yaw) - dx/dt of the lidar x (header stamps, 0.5 s smoothing); residual res = vb_ref - ff. Ideal ESO: z2 = -res. (The lidar still enters vb_ref: lidar errors common to the EKF are not independent. The OAK-D reference exists only for a few runs.)

| run | events | corr(z2, -res) at lag 0 | best lag [s] (z2 behind -res) / corr there | RMS z2 / RMS res | RMS(z2) / RMS(res) [mm/s] | RMS of the EKF belt-speed change [mm/s] | corr(z2, -d vb_hat) |
|---|---|---|---|---|---|---|---|
| proto_adrc_10_r1 | 2 | 0.31 | 1.08 / 0.84 | 1.17 | 29.5 / 25.3 | 221 | 0.58 |
| proto_adrc_10_r2 | 2 | 0.38 | 1.10 / 0.83 | 1.21 | 30.8 / 25.6 | 224 | 0.60 |
| proto_adrc_10_r3 | 2 | 0.32 | 1.20 / 0.88 | 1.31 | 30.7 / 23.4 | 232 | 0.45 |
| fast15_adrc_r1 | 3 | 0.59 | 1.02 / 0.88 | 1.25 | 39.4 / 31.4 | 327 | 0.49 |
| rand_adrc_r1 | 18 | 0.57 | 1.10 / 0.86 | 1.30 | 42.2 / 32.5 | 236 | 0.54 |
| box25_adrc_r2 | 2 | 0.26 | 1.14 / 0.81 | 1.22 | 30.1 / 24.7 | 237 | 0.37 |
| box25_adrc_r3 | 2 | 0.06 | 0.94 / 0.64 | 0.92 | 34.4 / 37.6 | 229 | 0.58 |
| box25_adrc_r4 | 2 | 0.45 | 1.16 / 0.90 | 1.15 | 34.8 / 30.3 | 229 | 0.59 |

Mean over runs: best lag 1.09 s (0.94-1.20), correlation at that lag 0.83 (0.64-0.90), RMS ratio 1.19 (0.92-1.31); lag-0 correlation 0.37 (0.06-0.59).

## Do the data support "the ESO re-estimates what the EKF already provides"?
**No, not as stated.** The ESO does not reproduce the belt-speed change: z2 has an RMS of 30-42 mm/s, 12-15 % of the 220-330 mm/s speed step the EKF feed-forward carries. What z2 follows is the small residual that the feed-forward leaves (RMS ratio 0.9-1.3, correlation 0.64-0.90 once z2 is shifted by about 1.1 s). So the ESO and the EKF are complementary, not duplicates: the EKF takes the bulk, the ESO re-estimates a remainder of about 10 % of the step.
Two cautions: (1) z2 follows the residual about 1.1 s late (the ESO bandwidth, plus the 0.19 s lidar delay), so within the first second of a belt start it is not yet a correction; the zero-lag correlation is only 0.06-0.59. (2) The data do not show that the ESO term improves the response (no run with it switched off): "the ESO adds value" is also not supported; claim only that z2 tracks a residual of about 10 %. The positive correlation with the belt-speed change itself (0.37-0.60) is expected, the residual forms during the transients.
