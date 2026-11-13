# Which constraint was active at the design point (read-only answer, 13 Nov 2026)

Source: treadmill_matlab `design/pid_tuning_amax/pid_tuning_amax.md` (Phase 2, tuned profile, Ms 1.455, a_max 1.9, v_max 1.0; objective = smallest worst-case
belt-start peak) and `results/combined_table.csv`. Model, 1.0 km/h, sysid upper corner (worst) / nominal; command-noise limit = 1.5 x robot PID = 2.15 mm/s.

| | Worst-case Ms long / lat (limit 1.455 / 1.401) | Belt-start peak [mm] | v_cmd std [mm/s] (limit 2.15) | Peak accel. [m/s^2] (limit 1.9) | Saturation | Active constraint |
|---|---:|---:|---:|---:|---|---|
| PID (D on measurement) | 1.455 / 1.401 | -49.8 / -38.4 | 2.13 / 1.89 | 0.95 / 0.92 | none (|v| <= 0.57 of 1.0) | Ms; command std within 1 % of its limit (noise-limited from Ms 1.6) |
| SMC (lam 1.82, K 0.264) | 1.455 / 1.401 | -69.5 / -55.0 | 1.58 / 1.47 | 0.77 / 0.72 | none | Ms only; effectively a PI (layer 0.38 m, never left) |
| ADRC (wc 0.0443, wo/wc 48) | 1.455 / 1.40 | -122.9 / -98.9 | 0.84 / 0.83 | 0.33 / 0.31 | none | Ms only; wo/wc is at the grid edge (100 gives -121 mm) |

All three sit on the same Ms bound, so ADRC and SMC were pushed as hard as the PID. No sim estimate for "ADRC at Ms 1.455" is needed: it is the
design above (-123 mm sysid upper / -99 mm nominal belt start, command std 0.84 mm/s; Gazebo 9 Nov -95 mm, lab 11 Nov -105 to -113 mm). What stops
the ADRC and SMC from matching the PID's -50 mm is not the Ms bound but their structure at that bound: the PID's D term is worth ~20 mm
(SMC = PI -69.5 mm at the same Ms), and the ADRC's linear law is a PI with roll-off whose low crossover (wc 0.044) trades belt rejection for Ms.
The noise limit is far from binding for ADRC (0.84 of 2.15), so only a different law (not a retune) would use that margin.
Not done: any tuning change.
