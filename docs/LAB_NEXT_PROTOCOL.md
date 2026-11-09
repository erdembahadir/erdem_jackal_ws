# Lab session: controller comparison protocol, PID, SMC and ADRC (date: ____)

Turkish copy: `docs/LAB_GUNU_NEXT_PROTOCOL.txt` (same steps, same commands). Protocol:
treadmill_matlab `docs/comparison_protocol.md`. Expectations from Simulink and Gazebo: `analysis/comparison_gz/results/`.

**Scope, in this order:**
- a) robot, battery;
- b) P1 sync and build;
- c) engage smoke check, PID, SMC, ADRC;
- d) protocol at **1.0 km/h**: 3 repeats each of PID, SMC and ADRC, interleaved (PID r1, SMC r1, ADRC r1, PID r2, ...);
- e) protocol at 1.5 km/h, **PID and SMC only** (no ADRC), interleaved, only if time and **only with the joystick rule**
  (below);
- f) quick-look with the protocol metrics after every run.

**Time (estimate):** a) 5 + b) 15 + c) 8 + d) 9 runs x ~7 min = 63 + end of day ~10 → **about 1 h 40 min** without e).
e) adds 6 runs x ~7 min = 42 min → **about 2 h 25 min** with e). Each repeated run adds ~7 min. Start e) only if at least
50 min remain and the battery is still >= 50 %.

Stop for the day at the first abort that has no clear explanation. If an SMC or ADRC run shows visible oscillation or
chatter (wheels buzzing, the robot shaking), abort it (KEY first) and do no more runs with that controller today. The
other controllers may continue.

**Since 7 Nov all three controllers are tuned to the same worst-case modulus margin (Ms) as the PID** (treadmill_matlab
`design/ms_rule/ms_rule.md`). The PID is unchanged; **the SMC's gains changed** (gentler); the ADRC is new on the robot.

> **ADRC: decided 9 Nov.** ADRC runs **at 1.0 km/h only**, with the **x abort raised to 15 cm for ADRC runs only**.
> PID and SMC keep the 10 cm x abort. **No ADRC at 1.5 km/h.**
> Reason: tuned to the PID's worst-case Ms, the ADRC is slow, and in sim its belt-start x excursion is **about -11 cm** at
> 1.0 km/h (model -112 mm, -138 mm at the slowest sysid fit; Gazebo -109 mm), the console STOP about +11 cm. That exceeds
> the 10 cm rule on every run. 15 cm still leaves **more than 0.26 m** from the robot footprint to both belt ends (setpoint
> x 0.03 m, half length 0.254 m: at -15 cm 0.33 m to the rear end, at +15 cm 0.27 m to the hood; the supervisor's
> warning margin is reached about 37 cm behind the setpoint). At 1.5 km/h the model peak is about -14 cm (-135 mm), too
> close to 15 cm, hence no ADRC there. The y abort (2 cm) is the same for all three.

**Nobody touches the robot, the belt or the treadmill console during a run, except KEY at STOP.** The script steps the
setpoint by itself. Nobody corrects the robot.

**Rules.** Robot rules of `docs/LAB_DAY.md`:
- on the robot only `~/erdem_jackal_ws`, `~/erdem_jackal_data` and `~/CHANGES_BY_ERDEM.md` are touched;
- no apt / pip;
- nothing under `/etc/clearpath`, `robot.yaml`, `~/colcon_ws`, `~/jackal_*`, `~/maps`, `~/bags`;
- every change is logged in `~/CHANGES_BY_ERDEM.md`;
- every robot motion is started by hand;
- nobody on the belt, ever;
- belt data rule: nothing on the robot's estimator / controller reads `/treadmill/state`.

**Roles, all the time (`docs/BRINGUP.md`).**
- KEY: one person at the treadmill safety key, hand on it, eyes on the robot, does nothing else; the robot e-stop is
  within KEY's reach.
- PC: one person at the PC (console, recorder, protocol window), Jackal joystick within reach.
- Slack tether robot → handrail for every run with the belt moving.

## Stop order (every run with the belt moving)

**Planned end:** the protocol window beeps and prints `PRESS CONSOLE STOP NOW` → KEY presses treadmill console
**STOP** (never speed-down) → the robot stays engaged and follows the belt down → belt stopped → PC `d` → the protocol
window finishes by itself → Ctrl-C in `rec` → robot e-stop ON → safety key out.

**Abort: KEY FIRST.** KEY pulls the safety key → robot stays engaged and follows the belt down → belt stopped → PC `d` →
robot e-stop ON. **Never robot e-stop and never `d` while the belt moves** (the wheels stop and the belt carries the
robot off the rear). Joystick only if the robot heads for an edge, after the key, forward only, never neutral (joystick rule below). **Do not Ctrl-C the protocol window during an abort.**
It restores the nominal setpoint by itself when it sees the disengage or a supervisor fault. A fault phase steers toward
the nominal setpoint, the safe centre.

## Abort rules (verbatim, `docs/BRINGUP.md` as of 28 Oct, commit `29b1c35`)

> **Abort (any gate), immediately:** |x error| > 10 cm, |y error| > 5 cm, visible oscillation, an estimate fault (console `est INVALID`), or the console alarm `!!! PULL THE SAFETY KEY !!!`.
> Abort action: **KEY pulls the safety key first.** PC does NOT press `d` while the belt still runs (the robot would stand still and the belt would carry it off). While the estimate is valid the controller follows the belt down. Once the belt has stopped, PC presses `d`. Joystick only if the robot heads for an edge.
> Note on y: belt 0.50 m, robot 0.43 m, so **3.5 cm clearance per side**. The supervisor faults at |y| ~ 3.0 cm (5 mm margin, yaw 0) and warns at 2.0 cm, so the 5 cm abort is never reached on the belt. In practice treat **|y| > 2 cm (supervisor warning) as abort**.

Added since 28 Oct (same action, KEY first): console `COMMAND BUT NO WHEEL MOTION` (yellow) = abort.

**Exception for ADRC runs (decided 9 Nov, top of the sheet): |x error| > 15 cm**, at 1.0 km/h only. Everything else above
is unchanged and the same for all three controllers. `quicklook.py` checks the limit of the controller that ran (f).

**Joystick on a running belt: rule (7 Nov).** With the belt running, the joystick is used **only in an emergency** and
**only to drive forward**. It is **never held neutral**. **KEY first:** KEY pulls the key, then the joystick operator
drives the robot forward at about belt speed until the belt has stopped. The tether stays attached. **At 1.5 km/h this
is mandatory**: there the supervisor alone does not save the robot after a neutral hold (below).

Supervisor behaviour since 7 Nov (`docs/FAULT_BEHAVIOUR.md`; sim results: `analysis/teleop_release/README.md`):
- Any joystick message disengages the controller.
- When the joystick is released with the belt running, the supervisor no longer commands zero. It keeps the robot on the
  belt (`fault_track`, or `fault_walk` without a valid estimate), sounds the alarm (`!!! PULL THE SAFETY KEY !!!`), and
  stays latched until the belt has stopped. Then `x` resets it.
- Sim, key pulled 3 s after the release, PID and SMC (6 Nov SMC gains; the release logic is the supervisor's, the same for every controller):

  | Belt | Joystick before release | Result |
  |---|---|---|
  | 1.0 km/h | held neutral 0.5 s | stays on the belt (rear margin 0.16 m) |
  | 1.5 km/h | brief touch (0.1 s) | stays on the belt (rear margin 0.08-0.09 m) |
  | 1.5 km/h | **held neutral 0.5 s** | **falls off: 4.4 cm (PID) / 5.7 cm (SMC) past the rear end** |

  In the last case the wheels sit near zero while the joystick is held and for the 0.5 s mux timeout, then recover at
  0.5 m/s^2. No faster recovery is added (wheel slip on the belt is not modelled), so the rule above is what prevents it.

**The console's x / y are measured from the nominal x0, not from the stepped setpoint.** During the protocol, expect:
- **x:** about **+50 mm** for 20 s (from t0 + 30 s), with an overshoot to about +60 mm. That is far from the 10 cm abort.
- **y:** about **+10 mm** for 20 s (from t0 + 70 s), with an overshoot to about +12 mm.
- **ADRC differs:** belt start about **-11 cm**, STOP about +11 cm (within its 15 cm abort, top of the sheet); the x step
  creeps up to +50 mm without overshoot over about 17 s, the y step over about 18 s.

The 2 cm y abort leaves about 8 mm of headroom during the y step. The 2 Nov lateral bursts were +10 to +12 mm. A run
that reaches |y| > 2 cm is aborted and repeated; it does not count.

**Belt limits:** up-steps only; never speed-down with the robot on the belt; never above 1.8 km/h on the console.

## a) Find the robot, battery (~5 min)

As on 6 Nov (`docs/LAB_20261106.md` a): find `ROBOT_IP`, `ssh robot@$ROBOT_IP`, `tmux new -s erdem`. In **every** robot
window:

    source /etc/clearpath/setup.bash && source ~/erdem_jackal_ws/install/setup.bash && export ROS_LOG_DIR=~/erdem_jackal_data/ros_log

Battery >= 50 % (`ros2 topic echo --once /j100_0948/platform/bms/state | grep -E "percentage|voltage"`), `df -h ~` >= 15 GB.
**Note the battery voltage before every protocol run** (it goes in the run table, protocol section 2).

PC terminals (zenoh client): as on 6 Nov.

## b) P1 sync and build (~15 min)

Source = **`master`** (since 9 Nov it includes `adrc-plugin-20261107`: the ADRC plugin and the SMC / ADRC gains on the
common Ms rule; also `comparison-smc-20261106`, 6 Nov, and `teleop-release-20261107`, 7 Nov). Compared with the robot's code (the 28 Oct control package; 2 Nov tools) it changes:
- `erdem_treadmill_control`:
  - plugin list parameter;
  - `~/set_setpoint` keeps the integrators, and refuses a setpoint inside the supervisor's warning margins;
  - the SMC plugin (gains of 7 Nov: same worst-case Ms as the PID);
  - the ADRC plugin (`adrc`), and `ControlInput.sp_x/sp_y/sp_yaw` (the setpoint passed to the plugins);
  - `control_debug.compute_us`;
  - supervisor: a teleop release on a running belt enters `fault_track` / `fault_walk` instead of zero (merged 7 Nov);
  - tests;
- `erdem_treadmill_msgs`: `ControlDebug.compute_us` (new last field), a comment in `SetController.srv`;
- `erdem_treadmill_tools`:
  - `protocol_steps`, `protocol_metrics`, `bag_compat`;
  - `run_recorder` records `/treadmill/protocol_event`;
- the sim (belt ramp 0.2 m/s^2), docs and analysis.

The message change means **every package that uses `ControlDebug` is rebuilt** (the build line below does that).
Before syncing, P0 must have passed on the PC on this code (section "PC results" at the end).

PC (dry run first, read the list, then repeat without `-n`; never `--delete`):

    cd ~/erdem_jackal_ws && git fetch && git switch master && git pull --ff-only && git log --oneline -3
        # expected: "Merge branch 'adrc-plugin-20261107'" (b9dfeb8) or a later master commit on top of it
    rsync -avn --exclude=build/ --exclude=install/ --exclude=log/ --exclude=src/third_party/ --exclude=.venv_ftms/ --exclude=.git/ \
          --exclude=__pycache__/ --exclude=analysis/baseline_v1/par_n3/ --exclude=analysis/baseline_v1/par_n4/ ./ robot@$ROBOT_IP:erdem_jackal_ws/

Robot, window `build` (same preflight as 6 Nov):

    cd ~/erdem_jackal_ws
    nice -n 19 colcon build --packages-up-to erdem_treadmill_control erdem_treadmill_estimator erdem_treadmill_tools --parallel-workers 2
    source install/setup.bash
    echo "$(date): P1 synced (master b9dfeb8+: ADRC plugin, Ms-rule gains) + built control/estimator/tools/msgs" >> ~/CHANGES_BY_ERDEM.md
    ros2 pkg executables erdem_treadmill_tools | grep -E 'protocol_steps|protocol_metrics|station_keeping_console|run_recorder'   # 4 lines
    grep -c -E "SmcController|AdrcController" src/treadmill/erdem_treadmill_control/plugins.xml                                   # 2

Pass: build without errors, the checks as expected. Otherwise: stop, decide on the PC. Nothing moves before this passes.

### Start the stack

The robot is on the belt at the x0 tape (centre line, facing the console), belt stopped, safety key out, e-stop ON.
Windows `est` and `ctl`, the FTMS terminal on the PC, the **belt guard** and the console: all as on 6 Nov
(`docs/LAB_20261106.md` b). Then, robot `chk`:

    ros2 param get /controller_node plugins                 # expected: ['pid', 'ff_only', 'smc', 'adrc']
    ros2 param get /controller_node smc.v_min_sched         # expected: 0.15 (same as pid.v_min_sched)
    ros2 param get /controller_node smc.ff_filter_tau       # expected: 0.3
    ros2 param get /controller_node smc.q_x                 # expected: 1.1805 (the 7 Nov gains; 1.6 = old code)
    ros2 param get /controller_node adrc.v_min_sched        # expected: 0.15
    ros2 param get /controller_node adrc.ff_filter_tau      # expected: 0.3
    ros2 param get /controller_node adrc.wc_x               # expected: 0.18
    ros2 param get /controller_node adrc.use_ff             # expected: 1.0 (pure ADRC is a Simulink ablation only)
    ros2 param get /controller_node limits.v_max            # expected: 0.7
    ros2 param get /controller_node margins.x_warn          # expected: 0.1 (same as the supervisor)

**Setpoint check** (robot `chk`, controller **disengaged**, so nothing moves). An unsafe setpoint must be refused, and
the setpoint must stay unchanged:

    ros2 service call /controller_node/set_setpoint erdem_treadmill_msgs/srv/SetSetpoint "{x: 0.45, y: 0.0, yaw: 0.0}"
        # expected: success=False, message 'refused: footprint ... from the hood ...'
    ros2 topic echo --once /treadmill/control_debug --field ex       # expected: within a few mm of 0 (robot at x0, setpoint 0.03)

If the call returns `success=True`, the robot runs old code: stop and check the sync.

PC console: `r`, then wait for `est OK`.

**Selecting the controller** (robot `chk`, only while **disengaged**):

    ros2 service call /controller_node/set_controller erdem_treadmill_msgs/srv/SetController "{name: smc}"     # or pid, adrc
    ros2 topic echo --once /treadmill/control_debug --field controller                                       # expected: smc (or pid, adrc)

## c) Engage smoke check, PID, SMC, ADRC (belt stopped, ~8 min)

Safety key out, belt stopped, `est OK`, nobody touching.

1. Release the robot e-stop. Robot `chk`: `ros2 topic echo --once /j100_0948/platform/emergency_stop` → `data: false`.
   Wait about 2 s until `ROBOT E-STOP` is gone from the console.
2. Controller `pid` (above). Robot `rec`: `ros2 run erdem_treadmill_tools run_recorder --ros-args -p label:=smoke_pid`.
3. PC console: `e`. **Pass:** `ENGAGED`, `sup normal`, `est OK`, the robot stays put (|x|, |y| < 1 cm), no
   `engage refused`. Hold 20 s, then `d`, then Ctrl-C in `rec`.
4. Controller `smc`, label `smoke_smc`, the same 20 s. **Additional pass for the SMC:** no audible or visible wheel
   chatter.
5. Controller `adrc`, label `smoke_adrc`, the same 20 s, the same additional pass. (Belt stopped: the ADRC holds x and
   yaw only, like the others in low-speed mode; its loop is slow, so a few mm of slow drift back to the setpoint is
   normal.)
6. Back to `pid`.
7. **Fail** (`engage refused: ...` or chatter): note the exact text. No protocol runs with that controller today.

## d) Protocol at 1.0 km/h: PID r1, SMC r1, ADRC r1, PID r2, SMC r2, ADRC r2, PID r3, SMC r3, ADRC r3 (~7 min per run)

Nine runs, ADRC with its 15 cm x abort (top of the sheet). Interleaving spreads battery and belt warm-up over the three
controllers; keep the order also after a repeat (a repeated run goes in at its place in the next round, not at the end).

Before each run:
- c) passed;
- robot at x0 (after a run it stands at the nominal setpoint; re-place only with the e-stop ON);
- controller selected and checked (above), `est OK`;
- tether attached;
- **safety key in, its clip on KEY**;
- e-stop released and `ROBOT E-STOP` gone;
- FTMS terminal running;
- battery voltage noted.

Labels: `proto_<ctrl>_10_r<n>`, e.g. `proto_pid_10_r1`, `proto_smc_10_r1`, `proto_adrc_10_r1`. `protocol_steps --controller`
takes the same name (`pid`, `smc`, `adrc`).

1. Robot `rec`: `ros2 run erdem_treadmill_tools run_recorder --ros-args -p label:=proto_pid_10_r1`
2. Robot window `proto`:

       ros2 run erdem_treadmill_tools protocol_steps --controller pid --belt-kmh 1.0 --repeat 1

   It prints the nominal setpoint and `waiting for the controller to be ENGAGED`.
3. PC console `e`. `ENGAGED`, `sup normal`, `est OK`. The protocol window shows `engaged`.
4. **KEY:** treadmill console START, **speed-up only** to 1.0 km/h when the protocol window says
   `START THE BELT ... 1.0 km/h`. The window shows `t0` when the belt-speed estimate passes 0.05 m/s.
5. Nobody touches anything. The window announces each step:
   - x +50 mm at t0 + 30 s, back at t0 + 50 s;
   - y +10 mm at t0 + 70 s, back at t0 + 90 s.
6. At t0 + 110 s (about 2 min after the belt start) the window beeps: **`PRESS CONSOLE STOP NOW`** → KEY: console
   **STOP**. The robot stays engaged and follows the belt down.
7. Belt stopped → PC `d` → the window prints `protocol done` (it ends 15 s after STOP) → Ctrl-C in `rec` → e-stop ON
   between runs.

The window exits with `ABORTED: ...` if the controller disengages or the supervisor enters estop / fault before STOP. That
run does not count: note the reason and repeat it after the cause is clear.

## e) Protocol at 1.5 km/h, PID and SMC only (only if all 1.0 km/h runs of d) counted and there is time)

Order PID r1, SMC r1, PID r2, SMC r2, PID r3, SMC r3 (six runs, ~42 min). **No ADRC at 1.5 km/h** (top of the sheet).
Same steps, with `--belt-kmh 1.5`, console to **1.5 km/h**, labels `proto_<ctrl>_15_r<n>`, x abort 10 cm. **Only with the
joystick rule** (top of the sheet): forward only, never neutral, key first.

## f) Quick-look after every run (robot, window `chk`, ~15 s)

    B=~/erdem_jackal_data/bags/run_<time>_<label>                       # the path the recorder printed
    nice -n 19 ros2 run erdem_treadmill_tools protocol_metrics $B | tee $B.protocol_metrics.txt
    nice -n 19 python3 ~/erdem_jackal_ws/analysis/robot_bringup/quicklook.py $B | tee $B.quicklook.txt

`protocol_metrics` prints the protocol table: the same code as Simulink and Gazebo (it also writes
`$B.protocol_metrics.json`). The last three lines are the controller's computation time per cycle (median / p99 / max,
microseconds; Gazebo: median about 10-13 us). `quicklook.py` prints it as `compute() per cycle`. It refuses an aborted run, or a run whose step events are incomplete.

Check before the next run:
- `ABORT CHECK (...): ok` (`quicklook.py`; it applies 15 cm for `adrc`, 10 cm for `pid` and `smc`, 2 cm in y, over the
  engaged window, and flags an ADRC run with the belt above 1.0 km/h). `EXCEEDED` on a run that was not aborted live:
  the run does not count, note it, and treat it as an abort without a clear explanation until understood;
- `metadata.yaml` present;
- `/treadmill/protocol_event` in the counts (about 12 messages);
- `supervisor events 0`;
- `robot e-stop true ... while engaged 0`.

Ranges seen in Simulink (robot model, 1.0 km/h) and Gazebo, for orientation only (on 2 Nov the robot's belt-start peak
was larger than the model's):

| | PID | SMC (7 Nov gains) | ADRC |
|---|---:|---:|---:|
| Belt-start x peak [mm] | -56 (model), -72 at the slowest sysid fit; Gazebo -56 | -55, -70; Gazebo -55 | **-112, -138; Gazebo -109** |
| Console STOP x peak [mm] | +55; Gazebo +55 | +54; Gazebo +55 | **+111; Gazebo +110** |
| x step overshoot [%] / settling [s] | 22 / 4.2; Gazebo 24 / 4.4 | 16 / 4.9; Gazebo 17 / 5.0 | 0 / 17; Gazebo 0 / 17 |
| y step overshoot [%] | 12; Gazebo 20 | 14; Gazebo 11 | 9; Gazebo 6 |
| Computation per cycle, median [us] | Gazebo PC 9.5 | Gazebo PC 11.4 | Gazebo PC 9.8 |

Sources: treadmill_matlab `simulink/results/comparison_20261107_ms/tables.md` (robot model, 3 seeds) and
`analysis/comparison_gz/results/gz_vs_simulink.md` (Gazebo, 3 repeats each, 7 Nov).

A run far outside these ranges is not an abort reason by itself. Note it next to the run.

## End of today

As on 6 Nov: Ctrl-C everywhere (the FTMS terminal too), `tmux kill-session -t erdem`, robot on the charger, safety key
out. Robot checksums, then copy the bags **and the protocol event logs** to the PC:

    cd ~/erdem_jackal_data/bags && find . -type f -newermt <date> -print0 | sort -z | xargs -0 sha256sum > ~/erdem_jackal_data/robot_sha256_<date>.txt   # robot
    rsync -avP robot@$ROBOT_IP:erdem_jackal_data/bags/ ~/erdem_jackal_data/bags/                                                                  # PC
    rsync -avP robot@$ROBOT_IP:erdem_jackal_data/protocol/ ~/erdem_jackal_data/protocol_robot/                                                    # PC
    rsync -av robot@$ROBOT_IP:erdem_jackal_data/robot_sha256_<date>.txt ~/erdem_jackal_data/                                                      # PC

## PC results before this session (7 Nov, sim only; the 6 Nov results follow)

- `colcon test`, control package: 193 tests, all pass (twice in a row); tools 40. New: the ADRC port against the MATLAB block (1e-9, with and
  without feed-forward), the ADRC law properties, hardening for PID, SMC and ADRC, the ADRC setpoint step leaving its
  observer alone (node test), the config equality for `adrc.*`.
- Gazebo protocol at 1.0 km/h, PID / SMC / ADRC with the 7 Nov gains (before the ADRC jump change, which does not act
  without an estimate jump), 3 repeats each, interleaved: all nine complete,
  supervisor `normal` throughout. Gazebo matches the Gazebo-matched Simulink within 1-3 mm at the belt start and STOP for
  all three (`analysis/comparison_gz/results/gz_vs_simulink.md`).
- Sim validation of the robot launch files (`analysis/comparison_gz/results/p0_validation.md`, 7 Nov section):
  - SMC with the 7 Nov gains: dropout, limit, jump, blip **ALL PASS**;
  - ADRC: dropout and limit **ALL PASS**; in jump and blip every hardening check passes, but the "robot near the setpoint"
    check fails (131 / 137 mm, limit 100 mm) at the belt start and the final belt stop: the same slow belt rejection as in
    the ADRC decision at the top (both below its 15 cm abort), not the jump / hold handling.
  - ADRC jump handling: on a detected estimate jump the observer is re-initialised at the new measurement (true-pose
    excursion during a +30 mm jump: 20 mm, was 35 mm before the change).

## PC results, 6 Nov (sim only)

- `colcon test`: all pass. Control 166 tests, run three times in a row; estimator 77; tools 40; sim 3. They include:
  - the SMC port against the MATLAB block (1e-9);
  - the setpoint check (footprint gtest, node tests, refused setpoints);
  - hardening for PID and SMC (estimate jump, hold → resume);
  - the config equality checks.

  `test_estop_gate` failed once in about seven full runs, under load. It passes alone and in the last three full runs.
- Gazebo protocol at 1.0 km/h: `analysis/comparison_gz/results/gz_vs_simulink.md`. At the measured belt ramp of
  0.2 m/s^2 it matches the robot model within a few mm.
- Sim validation of the robot launch files (`analysis/comparison_gz/results/p0_validation.md`):
  - dropout (the BRINGUP P0 gate), limit, jump and blip: **ALL PASS** for PID and SMC;
  - limit and teleop show the refusal of x 0.45 m and y 0.03 m;
  - teleop (since the 7 Nov supervisor change, `analysis/teleop_release/README.md`): PID and SMC stay on the belt at
    1.0 km/h, and at 1.5 km/h after a brief touch. At 1.5 km/h with the joystick held neutral for 0.5 s they end
    4-6 cm past the rear end, hence the joystick rule above (mandatory at 1.5 km/h).
- dropout, limit and blip rerun with the new supervisor: ALL PASS for PID and SMC.
