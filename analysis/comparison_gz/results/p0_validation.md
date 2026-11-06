# P0 sim validation on branch comparison-smc-20261106 (6 Nov 2026)

`analysis/robot_bringup/validate_robot_launch.py --case <case> --controller <pid|smc>`. The `--controller` option is new:
it calls `~/set_controller` before engaging. The robot launch files run on the sim robot. Full output:
`p0_validation.log`; CSVs and logs in `analysis/robot_bringup/results/` (not in git).

| Case | PID (this branch) | SMC (this branch) | PID, **master's** controller_node |
|---|---|---|---|
| dropout (the BRINGUP P0 gate) | **ALL PASS** | **ALL PASS** | not run |
| limit | FAIL: one check, robot past the hood line (x max 0.471 m, hood margin -25 mm) | FAIL: the same check, identical numbers | FAIL: identical numbers |
| teleop | ALL PASS (x max 0.424 m, hood margin +22 mm) | FAIL: one check, hood margin -9 mm (x max 0.455 m) | not run |

All the other checks of every case pass for both controllers:
- wiring;
- G1 / G2 / G3 errors (max |x| <= 8.6 mm, |y| <= 1.2 mm);
- the fault latches;
- fault_track / fault_walk / fault_stopped / fault_teleop as specified;
- final zero command.

**The limit failure predates today's changes and is the same for both controllers.** `master`'s controller_node
(integrators reset on `set_setpoint`), built in a separate overlay, gives the identical x range. The case moves the
setpoint to x = 0.45 m to trigger the limit. In `fault_track` the supervisor keeps forwarding the controller's command,
which by design keeps tracking that setpoint. But x = 0.45 m leaves 0.70 - 0.254 - 0.45 = 4 mm between the robot and the
hood, so any overshoot crosses the line. The check fails on the test's setpoint, whatever the controller.

**The teleop difference is real but has the same root.** Both controllers drive toward the same x = 0.45 m setpoint
until the teleop stop. Outside its boundary layer the SMC's gain toward that setpoint (lam_x + q_x = 2.1 1/s) is above
the PID's (kp_x 1.8), so it gets 31 mm further before the stop.

**Proposal (not implemented):** `~/set_setpoint` should refuse a setpoint whose footprint margin is below the
supervisor's warning margin (x_warn 0.10 m, y_warn 15 mm). The validation case would then trigger the limit another way,
e.g. a push, as in the lateral case. The protocol's setpoints (x <= 0.08 m, |y| <= 0.01 m) are far inside. Until then,
`fault_track` tracks whatever setpoint was set, including one beyond the limits.
