# Offline estimator evaluation

Evaluate localizer / EKF changes on recorded data, without Gazebo and faster than real time, before any closed-loop run.
The real nodes (`lidar_localizer`, `treadmill_ekf`) are started with parameter overrides in a private DDS domain and fed from a bag (`ros2 bag play --clock`).

| step | tool |
|---|---|
| record sim bags (position sweep, closed-loop PID runs) into `~/erdem_jackal_data/sim_bags/` | `record_sim_bags.py [--only sweep run_steady run_step]` (starts and stops its own sim) |
| run variants on a bag -> `~/erdem_jackal_data/estimator_eval/<bag>/<variant>.npz` | `replay_eval.py BAG [--variant name:key=val,key=val ...] [--rate 2] [--real]` |
| tables / plot -> `results/<bag>.md` | `analyze_eval.py <bag name> [--machine label]` |
| real-sized scans proxy (merge two consecutive scans) | `densify_bag.py IN OUT` |
| timing on the robot, real XT32 bag | `robot_timing.sh BAG [rate]` (on the robot; see the header) |

Variants are any localizer parameters (`source_voxel`, `source_dither`, `source_dither_seed`, `icp_max_iterations`, ...); the default set is plain 0.02 / 0.04 / 0.08 and dithered 0.04 / 0.08.
The sweep bag has ground truth and `/eval/marker` (`capture_start`, `capture_end`, `pose x y`): the reference is captured from the scans after `capture_start` (robot at x0), the bias curve
is ICP minus ground truth per pose (5 mm steps, x0 +- 0.10 m in x, +- 0.03 m in y, belt stopped, controller off). Closed-loop bags (`run_*`, PID on the estimate, recorded online) give the ICP / EKF error in the runner's metric window.
Timing: `latency_ms` = scan received -> pose published (wall time of the machine running the replay), `registration` = ICP only. Replay at 2x: 50 ms between scans, no scan is dropped when latency < 50 ms (check "processed / expected").

Results: `results/*.md`, summary in `results/summary.md`.
