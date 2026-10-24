# Where x0 enters (one convention: treadmill frame, origin on the floor under the belt centre, +x toward the console)

x0 = +0.03 m. Checked in code and by measurement (`frame_check.py`: robot passive, controller not running).

| place | how x0 enters | applied | check |
|---|---|---|---|
| treadmill frame origin | belt centre = world origin (`treadmill_model.py`: belt centre (0,0,.), pivot at -L/2); Gazebo poses are in this frame | never shifted by x0 | belt/estop geometry (±0.446 m free travel) matches the observed belt leaving |
| runner placement | `Runner3.place`: `set_pose(ROBOT, x0, 0, z(x0), 0, -theta)`, z from the incline at x0 | once | ground truth after set_pose is exactly 30.0 mm and stays there (no settling drift) |
| reference capture pose | `lidar_localizer` `target_x` (= x0, `estimator.yaml`): scan points are put into the treadmill frame with `to_tm(target_, p)` and become the reference cloud | once | reference taught with the robot at 30.0 mm |
| registration / EKF | scan is registered against the reference in the treadmill frame; the EKF initialises from the lidar pose; estimate is the base_link pose in the treadmill frame | not applied again | estimate and ICP pose agree to 0.1 mm; ground truth model and base_link coincide (link pose in the model frame is 0) |
| controller setpoint | `controller_node` `setpoint.x` (= x0): `ex = estimate.x - setpoint.x` (estimate absolute) | once | run_matrix.py asserts setpoint.x == target_x == --x0 |
| oracle estimate | Gazebo model pose x, absolute | not shifted | |
| supervisor limits | absolute estimate x against the belt end / hood (`geometry.*`) | not shifted (geometry, not x0) | `test_supervisor_geometry.py` |
| ground-truth metrics | `Runner3.metrics`: x error = Gazebo x - x0; csv `x` is this error; `est_rms_*` use `estimate.x - x0 - gt`; `left_belt` uses `x + x0` | once (est_rms and left_belt were wrong by x0 until the v1.2 quick check) | `bias_split.py` |

Result: x0 is applied exactly once everywhere; the frames are consistent. The ~9 mm x difference between estimate and ground truth is **not** a frame error: it is a registration bias that depends on where the taught pose falls on the source voxel grid (`displacement_scan.py`, see `../investigation_v1.2_open_items.md`).
