# Sim validation of the robot launch files, PID, SMC and ADRC (6-7 Nov 2026)

## 7 Nov: ADRC and the retuned SMC (gains of the common Ms rule, treadmill_matlab design/ms_rule/ms_rule.md)

Same cases, `--controller adrc` and `--controller smc` on the `adrc-plugin-20261107` code. Logs: `p0_validation_g.log`
(all eight), `p0_validation_h.log` (ADRC jump and blip with the jump re-initialisation of the ESO, SMC blip repeated after a
rebuild during its first run).

| Case | SMC (7 Nov gains) | ADRC |
|---|---|---|
| dropout (the BRINGUP P0 gate) | **ALL PASS** | **ALL PASS** |
| limit | **ALL PASS** | **ALL PASS** |
| jump (estimate jump, re-entry) | **ALL PASS** | every hardening check passes; **FAIL "robot near the setpoint throughout"** (130.6 mm) |
| blip (hold → resume) | **ALL PASS** | every hardening check passes; **FAIL "robot near the setpoint throughout"** (137.0 mm) |

**The ADRC's failures are not the hardening.** Largest true |x error| per phase, ADRC:

| Phase | jump case | blip case |
|---|---:|---:|
| G2 belt start 0 → 0.30 m/s | 119 mm | 118 mm |
| jump / jump back (estimate +30 mm and back, valid) | 20 / 20 mm | - |
| blip / resume (lidar paused 0.45 s) | - | 1.0 / 2.2 mm |
| stop (belt 0.40 m/s → 0 at the end of the case) | **131 mm** | **137 mm** |

The 100 mm limit of that check (the same as the lab's 10 cm abort) is exceeded at the belt start and at the final belt
stop: the ADRC's slow belt rejection under the common Ms rule (model: -112 mm belt start at 1.0 km/h, +134 mm STOP at 1.5
km/h). This is the open lab decision on the x abort threshold for the ADRC, not a defect of the jump / hold handling.

**Jump handling changed on 7 Nov after the first run:** on a detected estimate jump (new `ControlInput.jump`) the ADRC
re-initialises its observer's position estimate at the new measurement and keeps the disturbance estimate, as after a
hold; the MATLAB block does the same (reentry 2). Without it the ESO reads the jump as a disturbance: in the first run the
true robot moved 35 mm during the +30 mm jump, with it 20 mm. The Simulink protocol results are unchanged (no jumps in the
protocol; tables identical).

## 6 Nov

`analysis/robot_bringup/validate_robot_launch.py --case <case> --controller <pid|smc>`: the robot launch files on the sim
robot, belt ramp 0.2 m/s^2 (`treadmill.yaml` since 6 Nov). The table holds the last valid run of each case. Logs:
`p0_validation_c.log` (dropout, jump/blip PID), `_d` (blip SMC), `_e` (jump), `_f` (limit, teleop).
`p0_validation_a.log` is the earlier run (before the setpoint check, sim ramp 0.5).

| Case | PID | SMC |
|---|---|---|
| dropout (the BRINGUP P0 gate) | **ALL PASS** | **ALL PASS** |
| limit | **ALL PASS** | **ALL PASS** |
| teleop | all pass except "robot stayed on the belt" (x min -0.774 m) | the same (x min -0.769 m) |
| jump (estimate jump, re-entry) | **ALL PASS** | **ALL PASS** |
| blip (hold → resume) | **ALL PASS** | **ALL PASS** |

## What the cases check now

**limit / teleop:**
- the protocol's x step to 0.08 m is accepted;
- `~/set_setpoint` refuses x 0.45 m (`refused: footprint -0.004 m from the hood at x 0.450 m (warning margin 0.100 m)`)
  and y 0.03 m (`... 0.005 m from the belt side edge ...`);
- the supervisor's estimate drifts toward the hood (relay, test-only, 0.1 m/s) until its longitudinal limit latches. That
  happened after 0.32 m of drift for both controllers;
- `fault_track` keeps the real robot on the protocol setpoint (x 0.03-0.14 m) until the "key" stops the belt;
  `fault_stopped`.

**jump:**
- the controller reads the estimate through a relay that jumps +30 mm and back, staying valid;
- both jumps are detected (`jump_count +2`);
- the feedback moves at exactly the re-entry rate (largest step 1.000 x `reentry_rate_x * dt`, with dt from the debug
  stamps);
- no supervisor event at all.

**blip:**
- the lidar localizer pauses for 0.45 s;
- supervisor `hold,lidar_outage` → `resume,lidar_outage`, no fault;
- re-entry from zero feedback, rate-limited.

**Update 7 Nov:** the supervisor now keeps the robot on the belt after a teleop release (decision of 7 Nov). The teleop
case was redesigned and rerun at 1.0 and 1.5 km/h: `analysis/teleop_release/README.md`. The section below describes
the behaviour before that change.

## Teleop: a property of the fault design, not of the controller or of today's changes

After the teleop message, `fault_teleop` commands zero (FAULT_BEHAVIOUR.md: "zero command from then on, so the robot
does not resume when the joystick is released"). The wheels stop on a running belt. With the "key" pulled 1 s later and
the belt stopping at 0.2 m/s^2, the robot is carried 0.85 m back from x 0.08 m, past the rear end: about 0.40 m during
the 1 s and 0.40 m while the belt stops, plus the time between the fault and the teleop. The result is identical for PID and SMC because no controller acts after the teleop.

The case passed before only because its old setpoint (x 0.45 m) started the robot 0.42 m further forward, and the sim
belt stopped at 0.5 m/s^2.

On the real belt the key stops at about -0.44 m/s^2. From x 0.08 m with a 1 s reaction, the robot is carried
v (1 s) + v^2 / 0.88. At 1.0 km/h that is 0.37 m and it stays on; at 1.5 km/h it is **0.61 m**, past the rear end
(0.53 m of room). **Not changed here** (a supervisor design decision), but the lab
sheet now says what to do.

## Harness problems found and fixed today (test code, not the code under test)

1. **A physical push as the limit trigger.** At 250 N held, and also at about 65 N ramped, the sim localizer lost track
   of the shoved robot. The estimate went invalid, so the run tested the dropout path instead of the limit. Replaced by
   the drift of the supervisor's estimate.
2. **Drifting both nodes' estimate:** the controller cancelled the drift by moving the robot backwards, so the
   supervisor never saw the hood. Now only the supervisor reads the drift.
3. **`ros2 param set` as a blocking subprocess** stopped the relay while the nodes switched to it, which created an
   artificial outage. The parameters are now set through the probe's own `SetParameters` client.
4. **The rate-limit check assumed 20 ms cycles;** sim-clock cycles are sometimes 22 ms. It now uses the debug-stamp dt.
5. **The fixed 6 s wait for the control nodes:** discovery sometimes takes longer, which gave an empty supervisor status.
   It now waits for the first status (1.9 s typical).
6. **Sim start failures** (the platform controllers never got `robot_description`; no IMU, so the estimator never
   became valid, or the mux had no output): 7 times from 18:04 on. Stopping the long-running `ros2` CLI daemon before
   each run helped, but did not remove them (one more failure afterwards). The runners now stop the daemon and retry
   once on a failed start. The cause is not found. The failed runs are kept in the logs and in
   `~/erdem_jackal_data/protocol_gz_ramp02/failed_starts/`.
