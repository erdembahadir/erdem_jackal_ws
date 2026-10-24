# Parallel runner: state on branch `wip/parallel-runner` (work in progress, not merged to master)

Infrastructure only: no estimator / controller code or defaults changed. The tree builds (python compiles, `colcon build --packages-select erdem_treadmill_sim` ok).
Default parallelism is still **1** (`DEFAULT_PARALLEL` in `managed_matrix.py`); the v1.3 matrix was not started.

## What works (validated before the stall)
* `managed_matrix.py --parallel N` (also `run_matrix.py --parallel N`): N isolated instances, each with its own ROS_DOMAIN_ID (50+i), GZ_PARTITION `erdem_sim_i`, ROS_LOG_DIR, work folder
  `<data>/inst<i>/` (out/, data/, ros_log/, sim logs), headless sim (server only, no GUI/RViz), LOCALHOST discovery; shared work through claim files, results merged into `<out>/csv` and `<data>/csv`,
  health logs merged into `<out>/health.log`, `<data>/load.csv` (CPU/GPU every 5 s), `<out>/done` marker (ok / incomplete), no bags.
* Per-instance health checks unchanged (240 scans, RTF relative to the session median x0.8, no lidar-outage/watchdog holds, restart every 30 runs). Cleanup is per instance (only the launch's own session is killed);
  shm cleanup only removes segments that are unused AND older than 2 min. `sim.launch.py` honours `ERDEM_SIM_DOMAIN` (default 42, so a shell on the real robot's domain still cannot reach the sim).
* N=1 (`par_n1`, 306 s wall for 6 runs) and N=2 (`par_n2`, 261 s, both instances clean) ran with the code before the hardening below; they have not been compared with `parallel_validation_report.py` yet.
  `par_n3` and `par_n4` are INVALID (see the bugs) and are not committed.

## Diagnosis of the N=3 stall (inst2, domain 52)
Gazebo itself was fine (partition `erdem_sim_2`: sim clock 5900 s at RTF 1.0, sensor topics present). The ROS side never got `/clock`: `controller_manager` (inside the gz process) logged "No clock received" every second from
the first second (6927 times; 0 times in inst0/inst1). At 13:57:13 all inst2 nodes logged "clock jumped forward by 5900 s", the same second my first `gz topic -l` joined the partition: a new participant in the partition made Gazebo
re-advertise, and the `/clock` bridge connected. Conclusion: a discovery race at start-up (the bridge's subscription to the server's `/clock` advertisement was lost; nothing retried), not a hung server and not a dead bridge.
Evidence for the start-up race: `startup_race_test.py 3 3` (3 instances started simultaneously, old behaviour): in both completed trials only 1 of 3 came up ("sim did not come up", services never listed in 180 s) - the 3rd trial was stopped.
The old starts overlapped because the start lock was released as soon as the services were listed. The runner (`run_matrix`) also waited forever on `/clock` and the manager logged "complete" (rc 0, nothing left to do).

## Fixed on this branch but NOT yet tested
* `sim_session.start_sim`: holds the start lock until the instance is *really* up (`sim_ready.py`: ROS /clock advancing >= 2 s and >= 3 lidar scans); on failure one Gazebo discovery nudge (`gz topic -l` in the partition), else
  stop that instance and start again (3 attempts). `startup_race_test.py 3 3 --serial` is the check (expect 0 failures, compare with `startup_race_test.py 3 3`).
* `run_matrix.py`: stall watchdog thread (no sim-time progress or no lidar scans for 60 s -> run failed, partial run discarded, instance restarted, run retried once, then `failed_<tag>` marker and "FAILED" log), per-run wall-clock timeout
  (600 s), heartbeat file; `managed_matrix.py` kills a runner whose heartbeat is lost (120 s; 240 s grace at start), `load.csv` now counts live instances, `aborting` event stops new sessions on interrupt, "run failed permanently" => `done` = incomplete.

## The two bugs from the addendum
1. **"complete" after a hang (par_n3, inst2: 7051 s)**: root cause found (above). *Not fixed:* the manager still prints `[instN] complete after 1 sim session(s)` whenever the runner exits 0, even if the instance never did valid work.
   To do: log per-instance final status from facts (runs done by this instance with valid results, stalls, discards, sim-ready failures), never "complete" for an instance that stalled/was killed/produced no valid run; mark such runs FAILED/DISCARDED.
   The stall watchdog + readiness check should prevent the hang itself (untested). **All par_n3 results are invalid; rerun N=3 from scratch.**
2. **Interrupt handling (par_n4)**: *partly fixed:* `aborting` event prevents new sessions/restarts after "manager interrupted", threads are joined. *Not fixed:* the run in progress is not discarded on interrupt (its partial files stay in `inst*/`),
   no per-instance final status line, no "finished" line (the final summary is skipped when the interrupt is re-raised). To do: in the abort path discard in-progress runs (release claims, move partials to `discarded/`), write one final
   line per instance (`aborted: N runs valid, in-progress run discarded`) and a `finished ... INTERRUPTED` line, write `<out>/done` = `interrupted`. **par_n4 is invalid; rerun.** Validation only counts when every run is valid and every instance has a clean final status.

## Resume
    cd ~/erdem_jackal_ws && git checkout wip/parallel-runner
    source /opt/ros/jazzy/setup.bash && source install/setup.bash && unset RMW_IMPLEMENTATION ZENOH_CONFIG_OVERRIDE
    colcon build --packages-select erdem_treadmill_sim                         # sim.launch.py honours ERDEM_SIM_DOMAIN
    cd analysis/baseline_v1
    python3 startup_race_test.py 3 3 --serial      # new start-up: must show 0 failures (then 4 3 --serial)
    # implement the two bug fixes above, then re-validate (every run valid, each instance a clean final status):
    ./parallel_validation.sh 1 2 3 4               # ~25 min; wait for the file analysis/baseline_v1/par_validation.done
    python3 parallel_validation_report.py          # -> parallel_validation.md (wall, RTF per instance, scans, CPU/GPU, agreement with N=1)
    # pick the largest N that passes with margin, set DEFAULT_PARALLEL in managed_matrix.py, estimate the 132-run wall time (6 runs/N wall -> 132 runs)
Never `pkill -f` a pattern that appears in your own command line (it kills the shell). To clean up by hand: kill the `ros2 launch erdem_treadmill_sim` session (`kill -INT -<pid>`, then kill the processes whose session id is that pid),
then remove unused `/dev/shm` Fast DDS files (`fuser -s` says unused). Also found: `estimator_eval/replay_eval.py` leaves its estimator nodes running if `rclpy.init` fails (fixed by the re-exec without zenoh, but guard the start-up).
