# Delay injection +100 ms, Gazebo, 1.0 km/h (13 Nov 2026)

`controller_node` parameter `estimate_delay_ms` (default 0 = no change): the controller gets the estimate that long after it
arrived (resolution = the 20 ms control cycle; freshness is judged at the release time; the supervisor and the recorder see the
undelayed estimate). Runner: `run_protocol_gz.py --delay-ms 100` (sets it before engage), one run per controller,
`~/erdem_jackal_data/protocol_gz_delay/`. 0 ms reference: mean of 3 in `gz_vs_simulink.md` (7 Nov).

| Gazebo, lidar-pose metrics (tuned profile) | PID 0 / +100 ms | SMC 0 / +100 ms | ADRC 0 / +100 ms |
|---|---:|---:|---:|
| Belt-start x peak [mm] | -40.4, -41.9 / -46.7, -48.1 | -54.0 / -64.8 | -95.9 / -114 |
| x step overshoot [%] | 26.2, 27.7 / 29.6, 29.6 | 10.4 / 15.2 | 0 / 0 |
| Steady x RMS [mm] | 0.51, 0.47 / 0.66, 0.85 | 0.93 / 1.05 | 3.86 / 4.01 |
| Console STOP x peak [mm] | 41.6, 42.5 / 49, 46.8 | 54.4 / 67.6 | 97.6 / 118 |

0 ms: the same build and runner, `--delay-ms 0`, run today (PID twice, SMC and ADRC once); the 9 Nov tuned references
(`phase4_tuned_gz.md`: -42.9 / -56.7 / -95.0 mm) agree. **An earlier version of this file compared +100 ms with the 7 Nov
means (`gz_vs_simulink.md`), which were the robot PID and the pre-tuning SMC / ADRC gains; that was wrong and is replaced.**
The +100 ms delay worsens every controller: belt-start peak +6 mm PID (+15 %), +11 mm SMC (+20 %), +18 mm ADRC (+19 %).

All three complete, stable, supervisor `monitor` at the end, no events. Part 2 prediction (`design/timing`, `ms_rule.md`): stable,
worst-case Ms rising to ~1.9 (PID, SMC) and ~1.6 (ADRC) at +100 ms (tuned PID with ff tau 0.3: 2.76 at the sysid upper corner;
critical delay 0.168 s nominal). Consistent: no oscillation; the PID's overshoot and steady RMS rise a little, the SMC's steady RMS
only slightly up. PID repeat spread at the same setting is about 1-1.5 mm, so the deltas above are real.
