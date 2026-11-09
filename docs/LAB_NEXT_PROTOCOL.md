# Lab session: tuned controllers, protocol PID, SMC, ADRC and the old robot PID (date: ____)

Turkish copy: `docs/LAB_GUNU_NEXT_PROTOCOL.txt`, with the same steps and commands.

References:
- protocol: treadmill_matlab `docs/comparison_protocol.md`;
- design: treadmill_matlab `design/pid_tuning_amax/pid_tuning_amax.md` (branch `pid-tuner-20261109`);
- Gazebo checks: `analysis/comparison_gz/results/phase4_tuned_gz.md`.

**What is new since the last lab day:**
- **Gains:** all three controllers are optimised, not pole-placed. Each has the smallest worst-case belt-start peak at the
  robustness the robot already ran with (worst-case Ms 1.455) and the same command-noise limit.
- **The PID has a D term on the measured velocity:** the EKF's wheel speed minus the belt speed, not the lidar position.
- **Normal-operation limits:** v 1.0 m/s (was 0.7), a 1.9 m/s² (was 0.5), just below the platform's 2.0.
- **Fault behaviour:** unchanged. Fault phases keep 0.5 m/s² and 0.7 m/s.
- **New in the supervisor:**
  - a **braking-distance velocity barrier** near the hood and the rear end;
  - a **lateral barrier** that keeps the rotated footprint >= 5 mm from the side edges (it changes only w and never the
    forward command);
  - a 20 ms cap on its acceleration-limit interval.
- **Profiles:** gains and limits are switched with one launch argument, `profile:=tuned` (default) or `profile:=baseline`
  (the robot PID and limits until 9 Nov).

**Scope, in this order:**
- a) **platform acceleration limit check, read-only (first step)**;
- b) robot, battery;
- c) sync and build;
- d) **floor step test** (before any belt run);
- e) OAK-D ground-truth camera;
- f) engage smoke check;
- g) protocol at **1.0 km/h**: tuned PID, SMC, ADRC, 3 repeats each, interleaved;
- h) the **old robot PID** (profile baseline) twice, as the pole-placement baseline, if time allows;
- i) quick-look after every run.

**No 1.5 km/h today.**

**Time (estimate):**

| Step | Minutes |
|---|---:|
| a) platform check | 3 |
| b) robot, battery | 5 |
| c) sync and build | 15 |
| d) floor step test | 12 |
| e) OAK-D setup | 10 |
| f) smoke check | 8 |
| g) 9 runs × ~7 min | 63 |
| end of day | 10 |
| **Total without h)** | **about 2 h 05 min** |
| h) 2 runs × ~7 min, plus ~5 min for the profile switch | 19 |
| **Total with h)** | **about 2 h 25 min** |

Each repeated run adds ~7 min. Start h) only if at least 25 min remain and the battery is still **>= 25.3 V**.

**When to stop:**
- Stop for the day at the first abort that has no clear explanation.
- If an SMC or ADRC run shows visible oscillation or chatter (wheels buzzing, the robot shaking), abort it (KEY first)
  and do no more runs with that controller today. The others may continue.
- **A `barrier,...` event during a normal run** (quick-look, supervisor events: `barrier,hood`, `barrier,rear_end`,
  `barrier,side_left`, `barrier,side_right`) means the robot came close enough to an edge for a barrier to act: treat it
  as an abort without a clear explanation.

> **The SMC runs double as the PI-vs-PID comparison.** Tuned freely at Ms 1.455, the SMC converges to a PI: its boundary
> layer is 0.38 m, so it never leaves its linear part, and it is numerically equivalent to the tuned PI (kp 2.08,
> ki 0.48; sim peak −69.5 mm, the tuned PI −69.5 mm). Tuned PID against SMC is therefore also "with against without the D
> term" on hardware.

> **ADRC (decided 9 Nov, unchanged):**
> - ADRC runs at **1.0 km/h only**, with the **x abort raised to 15 cm for ADRC runs only**. PID and SMC keep the 10 cm x
>   abort.
> - Why it stays at 15 cm: the tuned ADRC's sim belt-start peak is **−123 mm** in the slowest lag case (Gazebo −98 mm
>   nominal), and −141 mm in the worst Monte Carlo sample. That is above 80 mm, and 27 mm (worst lag case) or 9 mm (worst
>   Monte Carlo sample) inside 15 cm.
> - Its x step creeps to +50 mm without overshoot and does not settle within the 20 s window. That is expected.

**Nobody touches the robot, the belt or the treadmill console during a run, except KEY at STOP.** The script steps the
setpoint by itself. Nobody corrects the robot.

**Rules.** Robot rules of `docs/LAB_DAY.md`:
- on the robot only `~/erdem_jackal_ws`, `~/erdem_jackal_data` and `~/CHANGES_BY_ERDEM.md` are touched;
- no apt / pip;
- nothing under `/etc/clearpath`, `robot.yaml`, `~/colcon_ws`, `~/jackal_*`, `~/maps`, `~/bags`. Step a) only **reads** them.
- every change is logged in `~/CHANGES_BY_ERDEM.md`;
- every robot motion is started by hand;
- nobody on the belt, ever;
- **belt data rule:** nothing on the robot's estimator / controller / supervisor reads `/treadmill/state`, the battery or the
  OAK-D. They are recorded only.

**Roles, all the time (`docs/BRINGUP.md`).**
- KEY: one person at the treadmill safety key, hand on it, eyes on the robot, does nothing else; the robot e-stop is within
  KEY's reach.
- PC: one person at the PC (console, recorder, protocol window, OAK-D recorder), Jackal joystick within reach.
- Slack tether robot → handrail for every run with the belt moving.

## Stop order (every run with the belt moving)

**Planned end:**
1. The protocol window beeps and prints `PRESS CONSOLE STOP NOW`.
2. KEY presses treadmill console **STOP** (never speed-down).
3. The robot stays engaged and follows the belt down.
4. Belt stopped → PC `d`.
5. The protocol window finishes by itself.
6. Ctrl-C in `rec` **and in the OAK-D window**.
7. Robot e-stop ON, safety key out.

**Abort: KEY FIRST.**
1. KEY pulls the safety key.
2. The robot stays engaged and follows the belt down.
3. Belt stopped → PC `d`.
4. Robot e-stop ON.

**Never robot e-stop and never `d` while the belt moves** (the wheels stop and the belt carries the robot off the rear).
Joystick only if the robot heads for an edge, after the key, forward only, never neutral (joystick rule below). **Do not
Ctrl-C the protocol window during an abort.** It restores the nominal setpoint by itself.

## Abort rules (verbatim, `docs/BRINGUP.md` as of 28 Oct, commit `29b1c35`)

> **Abort (any gate), immediately:** |x error| > 10 cm, |y error| > 5 cm, visible oscillation, an estimate fault (console `est INVALID`), or the console alarm `!!! PULL THE SAFETY KEY !!!`.
> Abort action: **KEY pulls the safety key first.** PC does NOT press `d` while the belt still runs (the robot would stand still and the belt would carry it off). While the estimate is valid the controller follows the belt down. Once the belt has stopped, PC presses `d`. Joystick only if the robot heads for an edge.
> Note on y: belt 0.50 m, robot 0.43 m, so **3.5 cm clearance per side**. The supervisor faults at |y| ~ 3.0 cm (5 mm margin, yaw 0) and warns at 2.0 cm, so the 5 cm abort is never reached on the belt. In practice treat **|y| > 2 cm (supervisor warning) as abort**.

Added since 28 Oct (same action, KEY first): console `COMMAND BUT NO WHEEL MOTION` (yellow) = abort.

**x abort per controller:**

| Controller | x abort |
|---|---|
| tuned PID, tuned SMC, baseline PID | 10 cm |
| tuned ADRC | **15 cm** (1.0 km/h only) |

y is 2 cm for all. `quicklook.py` checks the limit of the controller that ran.

**Joystick on a running belt: rule (7 Nov), unchanged.**
- With the belt running, the joystick is used **only in an emergency** and **only to drive forward**. It is **never held
  neutral**.
- **KEY first:** KEY pulls the key, then the joystick operator drives the robot forward at about belt speed until the belt
  has stopped. The tether stays attached.
- The supervisor barriers do not act on the joystick: the joystick goes through twist_mux, above the supervisor.

**What the console shows (x / y from the nominal x0):**
- **x:** about +50 mm for 20 s from t0 + 30 s, with an overshoot to about +65-70 mm for the tuned PID (sim 38 % in the
  slowest lag case). Far from the 10 cm abort.
- **y:** about +10 mm for 20 s from t0 + 70 s.
- **ADRC:** belt start about −10 to −12 cm, STOP about +10 cm; the x step creeps up without overshoot.

## a) Platform acceleration limit (READ-ONLY, the first step of the day, ~3 min)

The design assumes the platform's own limit is **2.0 m/s²** (package default, `clearpath_control` j100 `diff_4wd.yaml`), so
that our 1.9 m/s² always acts first. `robot.yaml` may override it. Robot, after `ssh` (see b) for the environment):

    ros2 param get /j100_0948/platform_velocity_controller linear.x.max_acceleration      # expected: 2.0
    ros2 param get /j100_0948/platform_velocity_controller linear.x.max_deceleration      # expected: -4.0
    grep -n -A12 "extras" /etc/clearpath/robot.yaml | grep -n -i "accel"                    # expected: nothing (no override)

**If `max_acceleration` is below 1.9: STOP and tell Erdem.** Do not change anything. The tuned profile would then be
clipped by the platform, and its turning-radius scaling would act. Note the three outputs.

## b) Find the robot, battery (~5 min)

As on 6 Nov (`docs/LAB_20261106.md` a): find `ROBOT_IP`, `ssh robot@$ROBOT_IP`, `tmux new -s erdem`. In **every** robot
window:

    source /etc/clearpath/setup.bash && source ~/erdem_jackal_ws/install/setup.bash && export ROS_LOG_DIR=~/erdem_jackal_data/ros_log

**Battery rule: >= 25.3 V, read with the robot standing still:**

    ros2 topic echo --once /j100_0948/platform/bms/state | grep -E "percentage|voltage"

- **Where 25.3 V comes from:** about 50 % charge (bags 26 Oct-2 Nov: 58-65 % = 25.9-26.5 V, 20 % = 22.7 V). The voltage
  sags under load.
- **Note:** G2c on 28 Oct ran at **21.7 V (8 %)**. The actuator lag did not depend on the battery
  (`analysis/actuator_battery/README.md`), but do not repeat that.
- **The voltage of every run** goes in the run table. quick-look prints it (start and end).

`df -h ~` >= 15 GB.

PC terminals (zenoh client): as on 6 Nov. **Every PC test or sim script refuses to run in this robot shell** (it needs
`sim_mode`). That is intended: the robot terminals are only for the robot.

## c) Sync and build (~15 min)

Source = branch **`tuned-controllers-20261109`** (not master). PC:

    cd ~/erdem_jackal_ws && git fetch && git switch tuned-controllers-20261109 && git pull --ff-only && git log --oneline -1
        # expected: "Lateral barrier: footprint >= 5 mm from the side edges (Gazebo pass); lab sheets updated" (or later)
    rsync -avn --exclude=build/ --exclude=install/ --exclude=log/ --exclude=src/third_party/ --exclude=.venv_ftms/ --exclude=.git/ \
          --exclude=__pycache__/ --exclude=analysis/baseline_v1/par_n3/ --exclude=analysis/baseline_v1/par_n4/ ./ robot@$ROBOT_IP:erdem_jackal_ws/

Dry run first, read the list, then repeat without `-n`. Never `--delete`.

What changes on the robot compared with master:
- **`erdem_treadmill_control`:**
  - PID law in `pid_law.hpp` with the D term on the measurement;
  - `ControlInput.v_wheel`;
  - profiles `config/profiles/{tuned,baseline}.yaml` and the launch argument `profile`;
  - supervisor: fault-phase limits, braking-distance barrier, rate-limit cap, `margins.ttc_time` (off);
  - tests;
- **`erdem_treadmill_tools`:** `sysid` `step_speeds`, `belt_video` (offline), the sim-environment guard;
- `quicklook.py`, docs, analysis.

Robot, window `build`:

    cd ~/erdem_jackal_ws
    nice -n 19 colcon build --packages-up-to erdem_treadmill_control erdem_treadmill_estimator erdem_treadmill_tools --parallel-workers 2
    source install/setup.bash
    echo "$(date): synced tuned-controllers-20261109 + built control/estimator/tools" >> ~/CHANGES_BY_ERDEM.md
    ls ~/erdem_jackal_ws/install/erdem_treadmill_control/share/erdem_treadmill_control/config/profiles/   # baseline.yaml tuned.yaml

Pass: build without errors, both profiles listed. Otherwise: stop, decide on the PC. Nothing moves before this passes.

## d) Floor step test with the new limit (robot on the lab floor, NOT on the belt, ~12 min, by hand)

The robot is on the lab floor with **1 m clear in front and behind**, e-stop released, nobody near, KEY at the robot e-stop.
The test drives 0 → ±v → 0 in 2 s holds; net travel about 0, largest excursion about 0.4 m.
- **Step sizes:** 0.05, 0.08, 0.10 and 0.20 m/s. The 0.05 / 0.08 m/s steps reach about 1 m/s²; 0.1 m/s already reaches
  the platform's 2.0.
- **Not through the supervisor:** the tool publishes to the robot's twist_mux input directly, so this tests the platform
  and the drive, not our 1.9 limit.

Robot, window `rec` (the tool records its own bag and checks the battery):

    ros2 run erdem_treadmill_tools sysid --ros-args -p profile:=linear_steps -p step_speeds:="[0.05, 0.08, 0.10, 0.20]"

Then:

    python3 ~/erdem_jackal_ws/analysis/actuator_battery/floor_step_check.py <the bag the tool printed>

- **PASS needs both:**
  1. the FOPDT fit: fit >= 85 %, gain K 0.95-1.05, lag + dead time <= 0.25 s (the barrier's assumption);
  2. the coarse slip check: the median IMU/wheel speed-change ratio >= 0.75 (26 Oct floor: 0.82 / 0.90).
- Both 26 Oct bags pass.
- **If it prints `FAIL`: STOP before the belt runs and tell Erdem.**
- **The slip check here is coarse** (IMU, since the localizer works only on the belt). The real wheel-vs-belt slip check
  is i)'s quick-look with the OAK-D belt speed.

Note the peak wheel acceleration of the 0.05 / 0.08 m/s steps (printed per step).

## e) OAK-D ground-truth camera (~10 min; offline ground truth only)

**Never an input to the estimator, controller or supervisor.** It runs on the PC only, over USB, with no ROS and no
network.

1. **Tags:** print `docs/ground_truth/apriltag_tag36h11_0-3_100mm.pdf` at 100 % (check the 100 mm scale bar). Tape IDs 0-3
   flat on the belt, spread around the loop. Measure and note the **belt loop length** and the tag positions.
2. **Camera:** OAK-D (A00110-INTL) on a fixed mount **above the belt, behind the robot**, looking down at the belt area
   behind the robot. The whole tag must be visible over at least ~0.5 m of travel, and the robot must not hide the tags
   in the camera's view. Fixed focus if possible. Mount it so nobody can bump it.
3. **Connection:** **USB3 port** on the PC (blue), with the external power supply if available.
   - First time on this PC: USB access needs a udev rule. **Your decision, it is a system change:**
     `SUBSYSTEM=="usb", ATTRS{idVendor}=="03e7", MODE="0666"` in `/etc/udev/rules.d/80-movidius.rules`, then re-plug.
4. **Rate check, once:**

       ~/venvs/depthai/bin/python ~/erdem_jackal_ws/docs/ground_truth/record_oakd.py --probe

   It prints the highest stable rate (120, 90 or 60 fps). Use that rate below.
5. **Per protocol run:** in a PC window `oakd`, **start before the belt start** and **stop (Ctrl-C) after the console
   STOP**, with the run's label:

       ~/venvs/depthai/bin/python ~/erdem_jackal_ws/docs/ground_truth/record_oakd.py --run <label> --fps <rate>

   It writes `~/erdem_jackal_data/ground_truth/<label>_oakd/`: video, per-frame host timestamps, factory intrinsics, summary.
   Note the dropped frames from the summary.

**Afterwards (PC, offline):**

    ros2 run erdem_treadmill_tools belt_video <dir>/video.mjpeg --intrinsics <dir>/intrinsics.json --timestamps <dir>/frames.csv \
         --loop-length <m> --bag <robot bag>

The bag is on the robot clock and the video on the PC clock. The belt-start cross-check prints their difference (estimate
lag + clock offset). Note `chronyc tracking` on both machines once.

## Start the stack (after d), robot back on the belt)

The robot is on the belt at the x0 tape (centre line, facing the console), belt stopped, safety key out, e-stop ON.
Windows `est` and `ctl`, the FTMS terminal on the PC, the belt guard and the console are all as on 6 Nov
(`docs/LAB_20261106.md` b), with **`ctl` started as**:

    ros2 launch erdem_treadmill_control control_robot.launch.py profile:=tuned

Robot `chk`:

    ros2 param get /controller_node pid.kp_x                # expected: 2.5824
    ros2 param get /controller_node pid.kd_x                # expected: 0.1826
    ros2 param get /controller_node pid.d_mode              # expected: 1.0   (D on the measurement)
    ros2 param get /controller_node smc.lam_x               # expected: 1.8166
    ros2 param get /controller_node adrc.wc_x               # expected: 0.04426
    ros2 param get /controller_node limits.v_max            # expected: 1.0
    ros2 param get /safety_supervisor limits.a_max          # expected: 1.9
    ros2 param get /safety_supervisor limits.fault_a_max    # expected: 0.5   (fault behaviour unchanged)
    ros2 param get /safety_supervisor barrier.d_min         # expected: 0.05
    ros2 param get /safety_supervisor barrier.lateral_d_min # expected: 0.008 (keeps >= 5 mm to the side edges)
    ros2 param get /safety_supervisor rate_limit_dt_max     # expected: 0.02
    ros2 param get /controller_node margins.x_warn          # expected: 0.1

**Setpoint check** (controller disengaged, nothing moves):

    ros2 service call /controller_node/set_setpoint erdem_treadmill_msgs/srv/SetSetpoint "{x: 0.45, y: 0.0, yaw: 0.0}"
        # expected: success=False, message 'refused: footprint ... from the hood ...'

PC console: `r`, then wait for `est OK`. **Selecting the controller** (only while disengaged):

    ros2 service call /controller_node/set_controller erdem_treadmill_msgs/srv/SetController "{name: smc}"     # or pid, adrc
    ros2 topic echo --once /treadmill/control_debug --field controller

## f) Engage smoke check, tuned PID, SMC, ADRC (belt stopped, ~8 min)

As before:
1. e-stop released.
2. Controller `pid`, `rec` label `smoke_pid`.
3. Console `e`. **Pass:** `ENGAGED`, `sup normal`, `est OK`, the robot stays put (|x|, |y| < 1 cm). Hold 20 s, then `d`,
   then Ctrl-C in `rec`.
4. The same for `smc` (no wheel chatter) and `adrc`.
5. Back to `pid`. **Fail:** note the text; no runs with that controller today.

## g) Protocol at 1.0 km/h: PID r1, SMC r1, ADRC r1, PID r2, SMC r2, ADRC r2, PID r3, SMC r3, ADRC r3 (profile tuned, ~7 min per run)

Before each run:
- robot at x0;
- controller selected and checked;
- `est OK`;
- tether attached;
- **safety key in, its clip on KEY**;
- e-stop released;
- FTMS terminal running;
- **battery >= 25.3 V and noted**;
- **OAK-D recording started**.

Labels: `proto_<ctrl>_10_r<n>` (`proto_pid_10_r1`, `proto_smc_10_r1`, `proto_adrc_10_r1`, ...). A repeated run goes in at
its place in the next round.

1. Robot `rec`: `ros2 run erdem_treadmill_tools run_recorder --ros-args -p label:=proto_pid_10_r1`
2. PC `oakd`: `record_oakd.py --run proto_pid_10_r1 --fps <rate>`
3. Robot `proto`:

       ros2 run erdem_treadmill_tools protocol_steps --controller pid --belt-kmh 1.0 --repeat 1

4. PC console `e`. **KEY:** console START, speed-up only to 1.0 km/h when the window says `START THE BELT ... 1.0 km/h`.
5. Nobody touches anything. The window steps x (+50 mm at t0 + 30 s, back at t0 + 50 s) and y (+10 mm at t0 + 70 s, back at
   t0 + 90 s).
6. At t0 + 110 s: **`PRESS CONSOLE STOP NOW`** → KEY: console STOP.
7. Belt stopped → PC `d` → `protocol done` → Ctrl-C in `rec` and `oakd` → e-stop ON between runs.

`ABORTED: ...` in the window: the run does not count. Note the reason and repeat it after the cause is clear.

## h) The old robot PID, twice (profile baseline; only if all nine runs of g) counted and >= 25 min remain)

1. **Switch the profile:** belt stopped, disengaged, e-stop ON.
2. Ctrl-C in `ctl`, then start it again:

       ros2 launch erdem_treadmill_control control_robot.launch.py profile:=baseline

3. **Check:**

       ros2 param get /controller_node pid.kp_x     # expected: 1.8
       ros2 param get /controller_node pid.d_mode   # expected: 0.0
       ros2 param get /safety_supervisor limits.a_max   # expected: 0.5

   The fault limits and the barrier are the same in both profiles.
4. **Runs:** `proto_pidbase_10_r1`, `proto_pidbase_10_r2` (**`base` in the label**: quick-look reads the profile from it),
   `protocol_steps --controller pid`, x abort 10 cm.
5. **Afterwards:** restart `ctl` with `profile:=tuned` before any further tuned run.

## i) Quick-look after every run (robot, window `chk`, ~15 s)

    B=~/erdem_jackal_data/bags/run_<time>_<label>
    nice -n 19 ros2 run erdem_treadmill_tools protocol_metrics $B | tee $B.protocol_metrics.txt
    nice -n 19 python3 ~/erdem_jackal_ws/analysis/robot_bringup/quicklook.py $B | tee $B.quicklook.txt

Copy its last line (`SUMMARY ...`: controller, profile, battery start → end, belt-start peak, command std, slip, levelling,
abort) into the run table. **Check before the next run:**
- `ABORT CHECK (...): ok` (15 cm for `adrc`, 10 cm otherwise, 2 cm in y);
- `profile tuned` (or `baseline` for the h) runs) and **no `ABOVE THE PROFILE LIMIT`**;
- `supervisor events 0`. **Any `barrier,...` event = abort without a clear explanation**;
- `robot e-stop true ... while engaged 0`;
- `battery: start >= 25.3 V`.

**What to watch** (not abort reasons; note them next to the run):
- **`WATCH command`, steady v_cmd std.** Sim with realistic noise: tuned PID ~6-8 mm/s, robot PID ~5-6 mm/s (G2c robot:
  5.8). More than about 1.5 × the baseline PID's on the robot = the D term amplifies more noise than modelled.
- **`WATCH slip`, wheel speed − (lidar dx/dt + belt speed).**
  - With FTMS only, a **rough indicator** (the FTMS reports the setpoint, up to 11 % low, and lags).
  - With the OAK-D belt speed (`--belt-speed <dir>/tag_speed.csv` after belt_video), the real check, also at the belt start.
  - A drifting or growing residual suggests slip.
- **`WATCH levelling`, x error against the IMU forward acceleration.** |r| > 0.5 points to a tilt-like localizer error
  (levelling).

**Orientation ranges** (not abort reasons; on 2 Nov the robot PID's belt-start peak was −70.5 mm, like the sim's slowest lag
case):

| | Tuned PID | Tuned SMC (= tuned PI) | Tuned ADRC | Baseline PID |
|---|---:|---:|---:|---:|
| Belt-start x peak [mm], sim nominal / slowest lag / Gazebo | −38 / −50 / −42 | −55 / −70 / −54 | −99 / −123 / −98 | −56 / −72 / −56 (robot 2 Nov −70.5) |
| x step overshoot [%], sim nominal / slowest / Gazebo | 26 / 38 / 28 | 9 / 14 / 10 | 0 / 0 / 0 | 22 / 30 / 24 |
| Console STOP x peak [mm], Gazebo | +42 | +56 | +98 | +55 |

## End of today

As on 6 Nov:
1. Ctrl-C everywhere (FTMS and OAK-D too), `tmux kill-session -t erdem`.
2. Robot on the charger, safety key out.
3. Robot checksums, then copy the bags, the protocol event logs and the floor-test bag to the PC:

       cd ~/erdem_jackal_data/bags && find . -type f -newermt <date> -print0 | sort -z | xargs -0 sha256sum > ~/erdem_jackal_data/robot_sha256_<date>.txt   # robot
       rsync -avP robot@$ROBOT_IP:erdem_jackal_data/bags/ ~/erdem_jackal_data/bags/                                                                  # PC
       rsync -avP robot@$ROBOT_IP:erdem_jackal_data/protocol/ ~/erdem_jackal_data/protocol_robot/                                                    # PC
       rsync -av robot@$ROBOT_IP:erdem_jackal_data/robot_sha256_<date>.txt ~/erdem_jackal_data/                                                      # PC

The OAK-D recordings are already on the PC (`~/erdem_jackal_data/ground_truth/`).

## PC results before this session (9-10 Nov, sim only)

- **`colcon test`, sim environment:** see the final commit message. The C++ PID matches the MATLAB block exactly in both D
  modes. New tests:
  - fault limits unchanged;
  - profiles;
  - barrier (unit + node);
  - TTC margin;
  - sim-environment guard;
  - belt_video / OAK-D offline-only guards.
- **Gazebo, tuned profile, 1.0 km/h:**
  - belt-start peak within 1.8-4.5 mm of Simulink;
  - **barrier never active**, supervisor events 0;
  - **no platform clipping** (≤ 0.2 mm/s, timing noise).
- **Gazebo runaway** (controller output forced, both profiles):

  | Forced output | Closest approach |
  |---|---|
  | +v_max | 3.4-3.7 cm from the hood |
  | −0.2 m/s | 4.3-4.4 cm from the rear end |
  | 0 (wheels stopped) | 4.4 cm from the rear end |
  | ±w_max at 1.0 and 1.5 km/h (lateral barrier) | 6.3-8.9 mm from the side edge |

  - Pass criteria: hood / rear end never within 2 cm; side never within 5 mm.
  - Without the barriers: into the hood, off the rear end, and 2.4 cm over the side edge.
  - Neither barrier ever activated in the normal protocol runs, the y step included.
- **Sim robustness** (Monte Carlo, 200 lag / timing samples): no unstable sample. Tuned PID belt-start peak worst
  61 mm, against 86 mm for the robot PID.
