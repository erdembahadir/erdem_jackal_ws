| run | hop | n | mean [ms] | std [ms] | min [ms] | max [ms] |
|---|---|---|---|---|---|---|
| ff_only_oracle | estimate stamp -> controller step | 1227 | 5.6 | 5.0 | 0.0 | 16.0 |
| ff_only_oracle | controller -> supervisor output (stamp of first supervisor tick >= controller tick; misleading, see next row) | 1227 | 0.3 | 2.2 | 0.0 | 20.0 |
| ff_only_oracle | controller -> supervisor output, content-based (cycles where v changed) | 1 | 0.0 | 0.0 | 0.0 | 0.0 |
| ff_only_oracle | content-based histogram (0-5 / 5-15 / 15-25 / >25 ms) | 1 | 1 | 0 | 0 | 0 |
| ff_only_oracle | supervisor -> twist_mux out | 1227 | 0.2 | 0.9 | 0.0 | 8.0 |
| ff_only_oracle | twist_mux out -> platform controller update | 1227 | 10.9 | 9.4 | 0.0 | 20.0 |
| ff_only_oracle | controller -> platform update (sum) | 1227 | 11.4 | 9.8 | 0.0 | 38.0 |
| ff_only_oracle | estimate stamp -> platform update (sum) | 1227 | 17.0 | 13.9 | 0.0 | 50.0 |
| ff_only_oracle | supervisor hop histogram (0-5 / 5-15 / 15-25 / >25 ms) | 1227 | 1207 | 4 | 16 | 0 |
| ff_only_oracle | controller period | 1226 | 20.0 | 0.7 | 14.0 | 26.0 |
| ff_only_oracle | supervisor tick phase vs first controller tick mod 20 ms: mean / std [ms] | 1226 | 11.73 | 9.79 | | |
| pid_estimate | estimate stamp -> controller step | 1399 | 3.7 | 4.8 | 0.0 | 16.0 |
| pid_estimate | controller -> supervisor output (stamp of first supervisor tick >= controller tick; misleading, see next row) | 1399 | 0.4 | 2.6 | 0.0 | 20.0 |
| pid_estimate | controller -> supervisor output, content-based (cycles where v changed) | 1277 | 19.8 | 2.2 | 0.0 | 26.0 |
| pid_estimate | content-based histogram (0-5 / 5-15 / 15-25 / >25 ms) | 1277 | 15 | 3 | 1258 | 1 |
| pid_estimate | supervisor -> twist_mux out | 1399 | 0.2 | 0.9 | 0.0 | 8.0 |
| pid_estimate | twist_mux out -> platform controller update | 1399 | 8.8 | 9.5 | 0.0 | 20.0 |
| pid_estimate | controller -> platform update (sum) | 1399 | 9.4 | 9.9 | 0.0 | 40.0 |
| pid_estimate | estimate stamp -> platform update (sum) | 1399 | 13.0 | 14.0 | 0.0 | 50.0 |
| pid_estimate | supervisor hop histogram (0-5 / 5-15 / 15-25 / >25 ms) | 1399 | 1368 | 4 | 27 | 0 |
| pid_estimate | controller period | 1398 | 20.1 | 3.4 | 14.0 | 140.0 |
| pid_estimate | supervisor tick phase vs first controller tick mod 20 ms: mean / std [ms] | 1405 | 17.29 | 6.78 | | |

Reading: "estimate stamp -> controller step" is the age of the newest estimate at the probe when the controller steps (oracle publisher / estimator rate). The stamp-based supervisor hop (0.3 ms mean) is an artefact: controller and supervisor timers fire at the same sim instant, the supervisor runs first and forwards the *previous* controller command (content-based: 1258 of 1277 changed commands arrive 15-25 ms late, mean 19.8 ms). The twist_mux hop is ~0.2 ms; the platform controller (ros2_control, update_rate 50 Hz) takes the command at its next update, 0-20 ms later (mean 8.8-10.9 ms). Run: steady 0.8 FF_ONLY oracle and step 0.3->0.8 PID estimate, 1 repeat each (probe.py + run_matrix.py).

## After the event-driven supervisor
First version (timer acts when nothing was published for 0.9 periods): content-based hop still 17.7 ms (`ev_supervisor_race/`, FF_ONLY oracle offset 88 ms): a timer tick that runs just before the command arrives publishes the previous command, and the command's own cycle at the same instant is skipped for dt = 0. Fixed by letting the watchdog act only when no command-driven cycle ran for 1.5 periods (test: command arriving after the timer at the same sim instant). Check with the fix: `ev_fix/`, `quick_check_step2.md`.
