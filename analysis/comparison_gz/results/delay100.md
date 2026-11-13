# Delay injection +100 ms, Gazebo, 1.0 km/h (13 Nov 2026)

`controller_node` parameter `estimate_delay_ms` (default 0 = no change): the controller gets the estimate that long after it
arrived (resolution = the 20 ms control cycle; freshness is judged at the release time; the supervisor and the recorder see the
undelayed estimate). Runner: `run_protocol_gz.py --delay-ms 100` (sets it before engage), one run per controller,
`~/erdem_jackal_data/protocol_gz_delay/`. 0 ms reference: mean of 3 in `gz_vs_simulink.md` (7 Nov).

| Gazebo, lidar-pose metrics | PID 0 / +100 ms | SMC 0 / +100 ms | ADRC 0 / +100 ms |
|---|---:|---:|---:|
| Belt-start x peak [mm] | -56.0 / -46.7 | -55.3 / -64.8 | -109 / -114 |
| x step overshoot [%] | 23.5 / 29.6 | 17.0 / 15.2 | 0 / 0 |
| Steady x RMS [mm] | 0.51 / 0.66 | 0.55 / 1.05 | 4.1 / 4.0 |
| Steady y RMS [mm] | 0.86 / 0.88 | 0.83 / 0.78 | 1.11 / 2.1 |
| Console STOP x peak [mm] | 55.1 / 49 | 55.1 / 67.6 | 110 / 118 |

All three complete, stable, supervisor `monitor` at the end, no events. Part 2 prediction (`design/timing`, `ms_rule.md`): stable,
worst-case Ms rising to ~1.9 (PID, SMC) and ~1.6 (ADRC) at +100 ms (tuned PID with ff tau 0.3: 2.76 at the sysid upper corner;
critical delay 0.168 s nominal). Consistent: no oscillation; the PID's overshoot and steady RMS rise a little, the SMC's steady RMS
doubles (1.05 mm), the ADRC changes least. One run each, so differences of a few percent are within the run-to-run spread.
