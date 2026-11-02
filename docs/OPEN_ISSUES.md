# Open issues

## Keyboard belt tool: `q` may not stop the belt (found 2 Nov 2026, sim, unresolved)

Pressing `q` sometimes left the sim belt target at 0.5 m/s instead of 0, in a live test of a km/h version of `keyboard_belt`.

* Misses with the km/h version: 9 of 19 runs. Misses with the committed 0.28 m/s version: 0 of 15 runs (8 of those through a
  `ros2 run --prefix` wrapper, not confirmed to have run that version).
* Suspected cause, untested: the test harness never read the tool's terminal output, and the longer status line of the km/h version
  could fill the terminal buffer and block the tool. The harness was not corrected and the test not repeated.
* The km/h version was reverted, so the tool is back at its 0.28 m/s behaviour. That does not prove the committed version is free of the problem.

**Rule until resolved, in the simulator: use space to zero the belt, not `q`.** `keyboard_belt` is sim-only. The real belt stops only via the treadmill console STOP or the safety key; the robot e-stop stops the wheels only.

## Run recorder: topics missing from the bags (found 2 Nov 2026)

`platform/safety_stop` and `rc_teleop/cmd_vel` are requested by `run_recorder` but absent from all `run_*` bags; check topic names/QoS before the next robot session.

Finding (lab-20261102): the names match the robot's twist_mux configuration, and QoS is not the cause, because `ros2 bag record` leaves a topic out when it has no publisher and the 28 Oct logs show no "Subscribed" line for these two (reproduced on the PC). Most likely nothing publishes them on the robot; to be confirmed with `ros2 topic info -v` (`docs/LAB_20261102.md`). `run_recorder` now records them with a best-effort subscription, so they show as 0 messages instead of being absent.

## Localizer levelling and EKF lidar noise (found 2 Nov 2026)

Localizer levelling: x/y wander of ~1.5-1.9 mm at rest correlates with accelerometer-based pitch/roll (corr up to -0.89); mechanism to be confirmed by a Recording B replay with levelling frozen. Lidar R in the EKF (5.11 mm) is ~25x the scan-to-scan noise; reason for the 5 mm floor to be checked before any change.

## ZED body tracking

ZED body tracking re-enables on reboot; it was off for the 28 Oct runs. Load ~140 % CPU when on.

Evidence check, 2 Nov 2026: the robot's records do not support "off for the 28 Oct runs". The journal shows `Body Track. enabled: TRUE` and `Starting Body Tracking` at 13:18 UTC on 28 Oct, with no stop, disable or restart of `clearpath-sensors` before 16:15 (G2c started at 15:40), and `robot.yaml` read `bt_enabled: true` at about 14:30 UTC that day. It does not re-enable by itself on reboot: it follows `robot.yaml`, set to `false` on 19 Oct and back to `true` on 21 Oct. A runtime call leaves no setting behind, and none is recorded. The 28 Oct bags have no ZED or diagnostic topics. ~140 % is the whole ZED container with tracking on; the share due to tracking has not been measured.
