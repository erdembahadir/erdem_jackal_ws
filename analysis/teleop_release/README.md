# Teleop release on a running belt (7 Nov 2026)

Decision of 7 Nov: when the teleop input stops while the belt is running, the supervisor keeps the robot on the belt:
`fault_track` with a valid estimate, `fault_walk` with an invalid one, instead of zero. Code:
`erdem_treadmill_control/src/safety_supervisor_node.cpp` (`teleop_release_locked`). Behaviour: `docs/FAULT_BEHAVIOUR.md`.
Branch `teleop-release-20261107`.

## Unit tests (`test/test_supervisor_fault_walk.py`, real supervisor, fault_mode walk, controlled clock)

| Test | Checks |
|---|---|
| `test_teleop_gives_way_then_tracks_on_release_with_the_belt_running` | in a limit fault, teleop → `fault_teleop` (zero while it lasts); release with the belt running → `fault_track` again, fallback station keeping |
| `test_teleop_release_on_running_belt_starts_fault_track` | station keeping, controller disengaged by the teleop, release → `estop,teleop_release`, `fault_track`, fallback command 0.3 - 1.0 x 0.07; belt stopped → `fault_stopped` |
| `test_teleop_release_with_invalid_estimate_walks` | estimate invalid, wheels moving → `fault_walk` at the last belt-speed estimate |
| `test_teleop_release_on_stopped_belt_is_quiet` | joystick positioning on a stopped belt (valid estimate, wheels still turning at the release) → no fault |
| `test_teleop_release_on_stopped_belt_in_a_fault_stays_zero` | in a fault, release with the belt stopped → stays `fault_teleop`, zero |

`colcon test` erdem_treadmill_control: 170 tests, 0 failures, run twice. The suite needed two test fixes: the fault-walk
file timeout went from 120 s to 300 s (five new cases), and an assertion in `test_setpoint_and_plugins` raced the
service call.

## Sim case (`validate_robot_launch.py --case teleop`)

- The robot is station keeping on the protocol setpoint.
- The operator takes the joystick, holds it neutral for `--teleop-time` s (the wheels stop), and lets go.
- The "key" is pulled only 3 s after the release.

Pass criterion: robot stayed on the belt. Also checked: `estop,teleop_release` → `fault_track`, still in `fault_track`
3 s after the release, `fault_stopped` after the belt stops, final command zero. Logs: `validation_20261107a.log`
(including the regression of dropout / limit / blip), `validation_20261107b.log`.

| Belt | Joystick held neutral | PID | SMC |
|---|---|---|---|
| 1.0 km/h | 0.5 s | **ALL PASS** (x min -0.285 m, rear margin 0.161 m) | **ALL PASS** (x min -0.289 m, 0.157 m) |
| 1.5 km/h | 0.1 s (brief touch) | **ALL PASS** (x min -0.358 m, 0.088 m) | **ALL PASS** (x min -0.371 m, 0.075 m) |
| 1.5 km/h | 0.5 s | **FAIL**, only "stayed on the belt": x min -0.490 m, rear margin **-0.044 m** | **FAIL**, the same check: -0.503 m, **-0.057 m** |

The release logic did its job in every run: `fault_track` within the 0.5 s release timeout. What the supervisor cannot
undo is the time the wheels spend near zero before it may act:
- the joystick held still;
- the twist_mux timeout of 0.5 s, during which the supervisor's lowest-priority output is ignored (so a shorter release
  timeout would not help);
- the climb back to belt speed at a_max 0.5 m/s^2 (0.83 s at 1.5 km/h).

At 1.0 km/h the room is enough. At 1.5 km/h only a brief touch fits.

**So the lab-sheet procedure stays necessary at 1.5 km/h:** KEY pulls the key at once, and the joystick operator drives
forward at about belt speed until the belt stops. The other option, not done (a design decision): let the recovery
after a teleop release accelerate faster than the 0.5 m/s^2 of normal operation (the platform allows 2 m/s^2).

Regression with the new supervisor (`validation_20261107a.log`): dropout (the P0 gate), limit and blip **ALL PASS** for
PID and SMC. Sim start failures: one (the SMC teleop at 1.0 km/h, first attempt; retried). The retry pattern also matched
a passing run once ("330 on platform/cmd_vel"); it is fixed.
