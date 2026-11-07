# Lab session: controller comparison protocol, PID and SMC (date: ____)

Turkish copy: `docs/LAB_GUNU_NEXT_PROTOCOL.txt` (same steps, same commands). Protocol:
treadmill_matlab `docs/comparison_protocol.md`. Expectations from Simulink and Gazebo: `analysis/comparison_gz/results/`.

**Scope, in this order:**
- a) robot, battery;
- b) P1 sync and build;
- c) engage smoke check, PID then SMC;
- d) protocol at **1.0 km/h**: 3 repeats PID and 3 repeats SMC, interleaved;
- e) protocol at 1.5 km/h, same, only if time;
- f) quick-look with the protocol metrics after every run.

Stop for the day at the first abort that has no clear explanation. If an SMC run shows visible oscillation or chatter
(wheels buzzing, the robot shaking), abort it (KEY first) and do no more SMC runs today. PID runs may continue.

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

**Joystick on a running belt: rule (7 Nov).** With the belt running, the joystick is used **only in an emergency** and
**only to drive forward**. It is **never held neutral**. **KEY first:** KEY pulls the key, then the joystick operator
drives the robot forward at about belt speed until the belt has stopped. The tether stays attached. **At 1.5 km/h this
is mandatory**: there the supervisor alone does not save the robot after a neutral hold (below).

Supervisor behaviour since 7 Nov (`docs/FAULT_BEHAVIOUR.md`; sim results: `analysis/teleop_release/README.md`):
- Any joystick message disengages the controller.
- When the joystick is released with the belt running, the supervisor no longer commands zero. It keeps the robot on the
  belt (`fault_track`, or `fault_walk` without a valid estimate), sounds the alarm (`!!! PULL THE SAFETY KEY !!!`), and
  stays latched until the belt has stopped. Then `x` resets it.
- Sim, key pulled 3 s after the release, PID and SMC:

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

Source = **`master`**, which includes the merge of `comparison-smc-20261106` (6 Nov). Compared with the robot's code
(the 28 Oct control package; 2 Nov tools) it changes:
- `erdem_treadmill_control`:
  - plugin list parameter;
  - `~/set_setpoint` keeps the integrators, and refuses a setpoint inside the supervisor's warning margins;
  - the SMC plugin;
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

    cd ~/erdem_jackal_ws && git switch master && git pull --ff-only && git log -1 --oneline     # expected: Merge branch 'comparison-smc-20261106'
    rsync -avn --exclude=build/ --exclude=install/ --exclude=log/ --exclude=src/third_party/ --exclude=.venv_ftms/ --exclude=.git/ \
          --exclude=__pycache__/ --exclude=analysis/baseline_v1/par_n3/ --exclude=analysis/baseline_v1/par_n4/ ./ robot@$ROBOT_IP:erdem_jackal_ws/

Robot, window `build` (same preflight as 6 Nov):

    cd ~/erdem_jackal_ws
    nice -n 19 colcon build --packages-up-to erdem_treadmill_control erdem_treadmill_estimator erdem_treadmill_tools --parallel-workers 2
    source install/setup.bash
    echo "$(date): P1 synced (master, incl. comparison-smc-20261106) + built control/estimator/tools/msgs" >> ~/CHANGES_BY_ERDEM.md
    ros2 pkg executables erdem_treadmill_tools | grep -E 'protocol_steps|protocol_metrics|station_keeping_console|run_recorder'   # 4 lines
    grep -c SmcController src/treadmill/erdem_treadmill_control/plugins.xml                                                       # 1

Pass: build without errors, the checks as expected. Otherwise: stop, decide on the PC. Nothing moves before this passes.

### Start the stack

The robot is on the belt at the x0 tape (centre line, facing the console), belt stopped, safety key out, e-stop ON.
Windows `est` and `ctl`, the FTMS terminal on the PC, the **belt guard** and the console: all as on 6 Nov
(`docs/LAB_20261106.md` b). Then, robot `chk`:

    ros2 param get /controller_node plugins                 # expected: ['pid', 'ff_only', 'smc']
    ros2 param get /controller_node smc.v_min_sched         # expected: 0.15 (same as pid.v_min_sched)
    ros2 param get /controller_node smc.ff_filter_tau       # expected: 0.3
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

    ros2 service call /controller_node/set_controller erdem_treadmill_msgs/srv/SetController "{name: smc}"     # or pid
    ros2 topic echo --once /treadmill/control_debug --field controller                                       # expected: smc (or pid)

## c) Engage smoke check, PID then SMC (belt stopped, ~6 min)

Safety key out, belt stopped, `est OK`, nobody touching.

1. Release the robot e-stop. Robot `chk`: `ros2 topic echo --once /j100_0948/platform/emergency_stop` → `data: false`.
   Wait about 2 s until `ROBOT E-STOP` is gone from the console.
2. Controller `pid` (above). Robot `rec`: `ros2 run erdem_treadmill_tools run_recorder --ros-args -p label:=smoke_pid`.
3. PC console: `e`. **Pass:** `ENGAGED`, `sup normal`, `est OK`, the robot stays put (|x|, |y| < 1 cm), no
   `engage refused`. Hold 20 s, then `d`, then Ctrl-C in `rec`.
4. Controller `smc`, label `smoke_smc`, the same 20 s. **Additional pass for the SMC:** no audible or visible wheel
   chatter.
5. Back to `pid`.
6. **Fail** (`engage refused: ...` or chatter): note the exact text. No protocol runs with that controller today.

## d) Protocol at 1.0 km/h: PID r1, SMC r1, PID r2, SMC r2, PID r3, SMC r3 (~7 min per run)

Before each run:
- c) passed;
- robot at x0 (after a run it stands at the nominal setpoint; re-place only with the e-stop ON);
- controller selected and checked (above), `est OK`;
- tether attached;
- **safety key in, its clip on KEY**;
- e-stop released and `ROBOT E-STOP` gone;
- FTMS terminal running;
- battery voltage noted.

Labels: `proto_<ctrl>_10_r<n>`, e.g. `proto_pid_10_r1`, `proto_smc_10_r1`.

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

## e) Protocol at 1.5 km/h (only if all six 1.0 km/h runs counted and there is time)

Same order and steps, with `--belt-kmh 1.5`, console to **1.5 km/h**, labels `proto_<ctrl>_15_r<n>`. **Only with the
joystick rule** (top of the sheet): forward only, never neutral, key first.

## f) Quick-look after every run (robot, window `chk`, ~15 s)

    B=~/erdem_jackal_data/bags/run_<time>_<label>                       # the path the recorder printed
    nice -n 19 ros2 run erdem_treadmill_tools protocol_metrics $B | tee $B.protocol_metrics.txt
    nice -n 19 python3 ~/erdem_jackal_ws/analysis/robot_bringup/quicklook.py $B | tee $B.quicklook.txt

`protocol_metrics` prints the protocol table: the same code as Simulink and Gazebo (it also writes
`$B.protocol_metrics.json`). The last three lines are the controller's computation time per cycle (median / p99 / max,
microseconds; Gazebo: median about 10-13 us). `quicklook.py` prints it as `compute() per cycle`. It refuses an aborted run, or a run whose step events are incomplete.

Check before the next run:
- `metadata.yaml` present;
- `/treadmill/protocol_event` in the counts (about 12 messages);
- `supervisor events 0`;
- `robot e-stop true ... while engaged 0`.

Ranges seen in Simulink (robot model, 1.0 km/h) and Gazebo, for orientation only (on 2 Nov the robot's belt-start peak
was larger than the model's):

| | PID | SMC |
|---|---:|---:|
| Belt-start x peak [mm] | -56 (model), -72 at the slowest sysid fit; Gazebo -57 | -45, -58; Gazebo -48 |
| x step overshoot [%] | 22; Gazebo 24 | 15; Gazebo 17 |
| y step overshoot [%] | 12; Gazebo 18 | 10; Gazebo 16 |
| Computation per cycle, median [us] | Gazebo PC 11 | Gazebo PC 13 |

A run far outside these ranges is not an abort reason by itself. Note it next to the run.

## End of today

As on 6 Nov: Ctrl-C everywhere (the FTMS terminal too), `tmux kill-session -t erdem`, robot on the charger, safety key
out. Robot checksums, then copy the bags **and the protocol event logs** to the PC:

    cd ~/erdem_jackal_data/bags && find . -type f -newermt <date> -print0 | sort -z | xargs -0 sha256sum > ~/erdem_jackal_data/robot_sha256_<date>.txt   # robot
    rsync -avP robot@$ROBOT_IP:erdem_jackal_data/bags/ ~/erdem_jackal_data/bags/                                                                  # PC
    rsync -avP robot@$ROBOT_IP:erdem_jackal_data/protocol/ ~/erdem_jackal_data/protocol_robot/                                                    # PC
    rsync -av robot@$ROBOT_IP:erdem_jackal_data/robot_sha256_<date>.txt ~/erdem_jackal_data/                                                      # PC

## PC results before this session (6 Nov, sim only)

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
