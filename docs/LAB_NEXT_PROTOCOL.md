# Lab session: tuned controllers, protocol PID, SMC, ADRC and the old robot PID (date: ____)
> **13 Nov 2026: the order of j), k), l) is replaced by `docs/LAB_13NOV.md` (randomized controller order, box block, calibration); the rules here stay.**

Turkish copy: `docs/LAB_GUNU_NEXT_PROTOCOL.txt`, with the same steps and commands.

References:
- protocol: treadmill_matlab `docs/comparison_protocol.md`;
- design: treadmill_matlab `design/pid_tuning_amax/pid_tuning_amax.md` (branch `pid-tuner-20261109`);
- Gazebo checks: `analysis/comparison_gz/results/phase4_tuned_gz.md`;
- timing fix: `analysis/timing_fix/PTP_PLAN.md` (procedure and rollbacks), `analysis/timing_fix/README.md` (findings),
  `analysis/timing_fix/belt_interaction.py` (offline OAK-D belt-interaction check).

## 0. Timing fix (FIRST, right after a)-c); approved by the lab on 10 Nov 2026)

**What and why.**
- On 28 Oct there was an **effective lag of 0.19 s between wheel-derived and lidar-derived motion** on the EKF's time line
  (not a confirmed clock offset). Uncompensated, it caused the 1.67 Hz limit cycle, which is held off today by the EKF
  parameter `lidar_time_offset` 0.19.
- The lab approved fixing it at the source on **10 Nov 2026**. The approval covers:
  - the lidar's time-source setting (PTP);
  - linuxptp on the robot;
  - the Hesai driver timestamp parameter `use_timestamp_type` (1 receive time → 0 lidar time).
- Full procedure, background and rollbacks: `analysis/timing_fix/PTP_PLAN.md` and `README.md`.

**Campaign rules (11 Nov 2026; for every belt run of this campaign):**
1. **The EKF `lidar_time_offset` stays 0.19 s, whatever the floor test gives.** The floor-test result is recorded as a
   measurement only; there is no "update the EKF value" step in this campaign. Why:
   - 0.19 s was validated on the belt (G2c on 28 Oct, the 2 Nov runs);
   - all controller tuning (gains, Ms, Monte Carlo) assumed it;
   - a lower value could bring back the 1.7 Hz oscillation.
2. **No PTP and no driver change today, unless BOTH:**
   - the floor test shows a clear, frequency-independent clock offset of the lidar line: `timing_offset_test.py` prints
     `SOURCE FIX (campaign gate): OPEN ...` (Q PASS, G < −0.03 s with `cmd->lidar_point` < −0.010 s, pure-delay check PASS);
   - **and** the lab confirms, today, the driver file in the owner's `~/colcon_ws` (the file F from T1 R2).
   
   Any other result, or no confirmation: skip T4-T6. Nothing at the source changes.

**Read this first: the fix may not be needed.**
- On the robot's own recordings the cloud stamps are already the robot PC's receive time, within ~3 ms of the firing.
  PTP can move them by milliseconds, not by 0.14 s.
- On 28 Oct the delay implied by the phase depended on frequency, which suggests part of the 0.19 s is belt dynamics.
- **The floor test T2 decides (gate T3):** apply T4-T6 only if the campaign gate is OPEN and the lab has confirmed the
  driver file (rule 2 above). Otherwise go straight to T7 (record only).

**Approval scope.**
- The approval says "in the Clearpath config", but Clearpath 2.9 does not launch the Hesai driver.
- On this robot the parameter is expected in the driver's YAML under `~/colcon_ws` (the owner's workspace).
- **The lab must confirm the driver file in `~/colcon_ws` before T4** (campaign rule 2). Without that confirmation, or if the
  file is somewhere else: skip T4-T6. The EKF stays 0.19 either way.

**Other users.** After the change the robot must work the same for everyone:
- the system clock is never set by our units (ptp4l master-only, software time stamps);
- the cloud topic / rate / frame / IP are unchanged;
- the cloud stays on the robot time line (T6 checks it, including after a power cycle).

Every step below has a rollback. Any failed check: roll back that step and the ones after it.

**Every robot change is one entry in `~/CHANGES_BY_ERDEM.md` (template, one per step done):**

    <date -u>: TIMING FIX step <T1|T4.1|T4.2|T4.3|T4.4|T5|T6> - approved by the lab on 10 Nov 2026 (lidar time source, linuxptp,
    Hesai driver timestamp parameter).
      What:     <exact change>
      Why:      effective lag 0.19 s between wheel-derived and lidar-derived motion (28 Oct); floor test before: G = <value> s;
                campaign gate <OPEN/CLOSED>; lab confirmation of the driver file: <who, time>
      Backup:   <file.bak-erdem-<date> / photo of the lidar page / none>
      Rollback: <exact command(s), from this section>
      Check:    <result>; other users: system clock untouched, cloud topic / rate / frame unchanged, cloud age <value> ms

**Time:**

| Steps | Minutes |
|---|---:|
| T1 + T2 + T3 | ~22 |
| T4-T6, only if the gate asks for them | ~33 |
| **Total** | **under 1 h** |

T7 (record only, no change) runs on the first belt run.

**T1. Read-only checks (robot, ~10 min; no change).**

    bash ~/erdem_jackal_ws/analysis/timing_fix/readonly_checks.sh        # report: ~/erdem_jackal_data/timing_fix/readonly_<time>.txt

Note from the report:
- **R2:** the driver's unit, and the file F with `use_timestamp_type` (expected value `1`).
- **R3:**
  - the interface `<if>` toward the lidar; whether it is a bridge;
  - `ethtool -T` (software time stamping is enough);
  - the lidar IP.
- **R1:** the architecture (the prepared .deb is amd64) and `df -h ~` (two floor bags with clouds, ~1.3 GB each).
- **R4 ages:**

  | Topic | Expected age |
  |---|---|
  | cloud | 100-106 ms |
  | joint_states | < 1 ms |
  | imu_0 | 15 / 30 ms |

  These say that the MCU streams are stamped on the robot PC, not with device time.

Then, by hand on the lab PC, open the lidar web page `http://<lidar ip>`:
- photograph the settings and status pages (the photo is the rollback record);
- note the time source and the PTP status;
- **change nothing.**

**T2. Floor test "before" (robot on the lab floor, NOT on the belt, ~10 min; Erdem starts the motion).**
- **Floor:** 1.5 m clear in front and behind, e-stop released, nobody near, KEY at the robot e-stop.
- **Motion:** the same steps as d), plus the raw cloud in the bag.

Commands:

    ros2 run erdem_treadmill_tools sysid --ros-args -p profile:=linear_steps -p step_speeds:="[0.05, 0.08, 0.10, 0.20]" \
        -p extra_topics:="['sensors/lidar3d_0/points']" -p dry_run:=true        # read the profile; then the same without dry_run
    python3 ~/erdem_jackal_ws/analysis/timing_fix/timing_offset_test.py <the bag the tool printed> --label before

- **Q must PASS.** If it prints INCONCLUSIVE, repeat the steps once.
- **Note:** G, the S line, the `effective lag ... from this run` line (a measurement only: the EKF stays 0.19) and the
  `SOURCE FIX (campaign gate)` line.
- This bag also serves d): run `floor_step_check.py` on it instead of a second step run.

**T3. Gate (from `~/erdem_jackal_data/timing_fix/timing_before.txt`).**
- **First the campaign gate:** T4-T6 only if the file says `SOURCE FIX (campaign gate): OPEN ...` **and** the lab has
  confirmed the driver file in `~/colcon_ws`. `CLOSED`, or no confirmation: no T4-T6, go to T7. The cases below explain G.
- **GATE PASS (|G| <= 0.03 s):** the lidar and the wheels agree on the floor. The lidar stamps are right.
  - **Do not do T4-T6. Go to T7.**
  - Log: "T3: gate pass, no source change".
- **G < -0.03 s and `cmd->lidar_point` < -0.010 s:** the lidar time line is ahead of the command (impossible physically).
  The lidar chain is wrong. Do T4-T6 **only with the campaign gate OPEN and the lab's confirmation**; otherwise tell Erdem.
- **G < -0.03 s, C PASS:**
  - with S PASS and F = `1` (receive time), the wheel / MCU line is late. That is not fixable at the source. Go to T7.
  - T4-T6 would only remove ~3 ms of jitter: **not in this campaign**.
- **G > +0.03 s:** the lidar is late. Look at the cloud age in T1 first. No PTP; tell Erdem.

**T4. PTP master (robot, sudo; ~15 min).** Each sub-step has its own rollback.

**T4.1 Install linuxptp from the offline .deb.** First copy it from the lab PC (PC terminal):

    ssh robot@$ROBOT_IP mkdir -p erdem_jackal_data/timing_fix
    scp ~/erdem_jackal_data/timing_fix/debs/linuxptp_4.0-1ubuntu1.1_amd64.deb robot@$ROBOT_IP:erdem_jackal_data/timing_fix/

Robot:

    sha256sum ~/erdem_jackal_data/timing_fix/linuxptp_4.0-1ubuntu1.1_amd64.deb
        # must be 4fdcbb6a67a2260ea6312c6e25bf03edbd206146d65242c50f3f8bc62378cc20
    sudo apt install ~/erdem_jackal_data/timing_fix/linuxptp_4.0-1ubuntu1.1_amd64.deb
    systemctl list-unit-files 'ptp4l*' 'phc2sys*' 'timemaster*'               # all disabled: installing starts nothing

- **Never enable the packaged `phc2sys@.service`.** It would steer the system clock from the network card.
- Rollback: `sudo apt purge linuxptp`.

**T4.2 Our config and unit:**

    sudo cp ~/erdem_jackal_ws/analysis/timing_fix/ptp/erdem-lidar-ptp4l.conf /etc/linuxptp/
    sudo cp ~/erdem_jackal_ws/analysis/timing_fix/ptp/erdem-ptp4l-lidar@.service /etc/systemd/system/ && sudo systemctl daemon-reload

Rollback:

    sudo rm /etc/linuxptp/erdem-lidar-ptp4l.conf /etc/systemd/system/erdem-ptp4l-lidar@.service && sudo systemctl daemon-reload

**T4.3 Start (not enable yet).** `<if>` comes from T1 R3; a bridge name is fine.

    sudo systemctl start erdem-ptp4l-lidar@<if>
    journalctl -u erdem-ptp4l-lidar@<if> -n 30 --no-pager      # "assuming the grand master role", port 1 ... MASTER
    sudo pmc -u -b 0 'GET PORT_DATA_SET'                       # portState MASTER

Rollback: `sudo systemctl stop erdem-ptp4l-lidar@<if>`.

**T4.4 Lidar web page: time source → PTP.**
- Settings: IEEE 1588v2, domain 0, UDP/IPv4, E2E (set the ones the page has).
- Save, then wait until the status shows locked (usually < 1 min).

Rollback: set the time source back to what the T1 photo shows, then save.

**T5. Driver time source (only after T4.4 shows locked; ~5 min).** F and `<driver unit>` come from T1 R2:

    cp F F.bak-erdem-$(date +%Y%m%d)
    sed -i -E 's/^(\s*use_timestamp_type:\s*)1\b/\10/' F
    diff F.bak-erdem-$(date +%Y%m%d) F                        # exactly one line: use_timestamp_type 1 -> 0
    sudo systemctl restart <driver unit>

- If the unit is `clearpath-sensors`, the ZED restarts too. If the camera does not come back, restart `clearpath-sensors` once more.
- Rollback: `cp F.bak-erdem-<date> F && sudo systemctl restart <driver unit>`.

**T6. Verify (~13 min).**

**T6.1** Run `python3 ~/erdem_jackal_ws/analysis/timing_fix/age_probe.py`:
- Pass: cloud age 95-130 ms, cloud stamp-interval std <= 0.5 ms.
- About ±37 s: a UTC/TAI mismatch → roll back T5, see PTP_PLAN.md V1.
- Anything else: roll back T5 and T4.4.

**T6.2** Floor test "after" (the same steps as T2):

    python3 ~/erdem_jackal_ws/analysis/timing_fix/timing_offset_test.py <bag> --label after \
        --compare ~/erdem_jackal_data/timing_fix/timing_before.json

Pass: Q, C, S and A all PASS.

**T6.3** Power cycle (lidar included).
1. 2 min after boot, run `age_probe.py` again: the cloud age must be 95-130 ms.
2. Check `ros2 topic hz /j100_0948/sensors/lidar3d_0/points`: 10 Hz.
3. Fail: roll back T5 and T4.3.

**T6.4** Only now enable at boot:
1. `sudo systemctl enable erdem-ptp4l-lidar@<if>`.
2. Repeat T6.3 once.

Rollback: `sudo systemctl disable --now erdem-ptp4l-lidar@<if>`.

**T7. EKF `lidar_time_offset`: stays 0.19 s (campaign rule 1; record only, no change).**
1. **Record** in the run table, as measurements: the floor value (`effective lag ... from this run` in `timing_before.txt`,
   and `timing_after.txt` if T4-T6 ran). **Do not edit `estimator_robot.yaml`.**
2. **Check** on the robot, window `chk`: `ros2 param get /treadmill_ekf lidar_time_offset` → `0.19`.
3. **Belt check (the first tuned-PID run in g):** quick-look `WATCH timing`, the lidar x line at 1.2-2.2 Hz.
   - It must be **<= 5 mm**. Calibration: the 28 Oct cycle gave 9.4 mm; G2c 0.9 mm; 2 Nov 0.7 mm.
   - Also check the belt-speed estimate std <= 15 mm/s.
   - Record the belt value too:
     `python3 ~/erdem_jackal_ws/analysis/timing_fix/timing_offset_test.py <run bag> --lidar pose --windows <steady A:B>`.
4. **If the line is > 5 mm:** check that the running node has 0.19 (step 2), note it, and tell Erdem before the next run.
   Do not try another value today.

Then continue with d) (on the T2 bag), e), f), ...

---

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
- **Timing fix (section 0, approved by the lab on 10 Nov 2026):** read-only checks and a floor timing test. PTP on the lidar
  and the driver timestamp parameter only if the floor test shows a clear, frequency-independent offset **and** the lab
  confirms the driver file in `~/colcon_ws`. The EKF `lidar_time_offset` **stays 0.19 s** for all belt runs (the floor
  value is recorded only).
- **Profiles:** gains and limits are switched with one launch argument, `profile:=tuned` (default) or `profile:=baseline`
  (the robot PID and limits until 9 Nov).

**Scope, in this order:**
- a) **platform acceleration limit check, read-only (first step)**;
- b) robot, battery;
- c) sync and build;
- 0) **timing fix** (section 0, right after c));
- d) **floor step test** (before any belt run; on the timing-fix T2 bag);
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
| 0) timing fix: T1-T3 (T4-T6 add ~33 if the gate asks for them) | 22 |
| d) floor step test (on the T2 bag) | 3 |
| e) OAK-D setup | 10 |
| f) smoke check | 8 |
| g) 9 runs × ~7 min | 63 |
| end of day | 10 |
| **Total without h)** | **about 2 h 20 min** (2 h 55 min with T4-T6) |
| h) 2 runs × ~7 min, plus ~5 min for the profile switch | 19 |
| **Total with h)** | **about 2 h 40 min** (3 h 10 min with T4-T6) |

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
- **exception, timing fix only (section 0; approved by the lab on 10 Nov 2026):** linuxptp (offline .deb), our ptp4l config
  and unit under `/etc/linuxptp` and `/etc/systemd/system`, the lidar's time-source setting, and the one value
  `use_timestamp_type` in the Hesai driver YAML. If that YAML is under `~/colcon_ws`, the lab must confirm it is covered first.
  Each with its rollback and a `~/CHANGES_BY_ERDEM.md` entry. Nothing else;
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

As on 6 Nov (`docs/LAB_20261106.md` a): find `ROBOT_IP`, `ssh robot@$ROBOT_IP`, `tmux new -s erdem`. **Since 11 Nov the robot is
on the new lab Wi-Fi "aksoy-lab" at `192.168.1.110`** (DHCP; check with `getent hosts cpr-j100-0948.local`), so
`export ROBOT_IP=192.168.1.110`; the PC zenoh endpoint is `tcp/192.168.1.110:7447`. In **every** robot window:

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

Source = branch **`timing-fix-20261110`** (master + the timing-fix tools; master = the tuned controllers since 10 Nov). PC:

    cd ~/erdem_jackal_ws && git fetch && git switch timing-fix-20261110 && git pull --ff-only && git log --oneline -1
        # expected: "Campaign rules: EKF lidar_time_offset stays 0.19 s, source-fix gate, effective-lag wording, OAK-D belt-interaction check; lab sheets updated" (or later)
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
- **`erdem_treadmill_tools`:** `sysid` `step_speeds` and `extra_topics` (the raw cloud for the timing test), `belt_video`
  (offline), the sim-environment guard;
- `analysis/timing_fix` (read-only checks, age probe, floor timing test with the campaign gate line, offline OAK-D
  belt-interaction check, PTP config and units: copied, not installed);
- `quicklook.py` (now also message ages and `WATCH timing`), docs, analysis.

Robot, window `build`:

    cd ~/erdem_jackal_ws
    nice -n 19 colcon build --packages-up-to erdem_treadmill_control erdem_treadmill_estimator erdem_treadmill_tools --parallel-workers 2
    source install/setup.bash
    echo "$(date): synced timing-fix-20261110 + built control/estimator/tools" >> ~/CHANGES_BY_ERDEM.md
    ls ~/erdem_jackal_ws/install/erdem_treadmill_control/share/erdem_treadmill_control/config/profiles/   # baseline.yaml tuned.yaml

Pass: build without errors, both profiles listed. Otherwise: stop, decide on the PC. Nothing moves before this passes.

## d) Floor step test with the new limit (robot on the lab floor, NOT on the belt, ~12 min, by hand)

The robot is on the lab floor with **1 m clear in front and behind**, e-stop released, nobody near, KEY at the robot e-stop.
The test drives 0 → ±v → 0 in 2 s holds; net travel about 0, largest excursion about 0.4 m.
- **Step sizes:** 0.05, 0.08, 0.10 and 0.20 m/s. The 0.05 / 0.08 m/s steps reach about 1 m/s²; 0.1 m/s already reaches
  the platform's 2.0.
- **Not through the supervisor:** the tool publishes to the robot's twist_mux input directly, so this tests the platform
  and the drive, not our 1.9 limit.

**The timing-fix T2 bag (section 0) already is this step run** (same profile, plus the cloud). Run the check on it and skip
the new run. If T2 was not done, robot window `rec` (the tool records its own bag and checks the battery):

    ros2 run erdem_treadmill_tools sysid --ros-args -p profile:=linear_steps -p step_speeds:="[0.05, 0.08, 0.10, 0.20]"

Then:

    python3 ~/erdem_jackal_ws/analysis/actuator_battery/floor_step_check.py <the T2 bag, or the bag the tool printed>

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

       ~/venvs/depthai/bin/python ~/erdem_jackal_ws/docs/ground_truth/record_oakd.py --run <label> --fps <rate> --show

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
    ros2 param get /treadmill_ekf lidar_time_offset         # expected: 0.19  (campaign rule: never changed this campaign)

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
2. PC `oakd`: `record_oakd.py --run proto_pid_10_r1 --fps <rate> --show`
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
- `battery: start >= 25.3 V`;
- **keep the OAK-D recording** of the run (`~/erdem_jackal_data/ground_truth/<label>_oakd/`, never delete or reuse a label):
  offline, `analysis/timing_fix/belt_interaction.py <bag> --belt-speed <dir>/tag_speed.csv` checks whether the belt speed
  changes when the robot accelerates (belt start, x steps).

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

## j) Disturbance test: cardboard strips (after the protocol runs; tuned PID, then SMC, then ADRC; 1.0 km/h, ~4 min per run)

**What:** flat cardboard strips, **3, 6 and 10 mm thick**, about **80 % of the belt width (~40 cm)**, placed by hand at the
front of the running belt so that **both wheels drive over them**. **Nothing taller than 10 mm, ever.** Plain cardboard only:
no tape, staples or loose layers.

**Rule exception, this test only:** the **placer** may touch the running belt, **only to lay a strip flat at the front edge**,
hands never further onto the belt than the strip's front edge and never near the robot. Everyone else: as in g).
The rear person never reaches onto the belt: a strip is picked up only after it has fallen off the rear end.

**Roles** (in addition to KEY and PC, `docs/BRINGUP.md`):
- **Placer**, at the front (console end), beside the belt: lays the strip on KEY's "go".
- **Rear person**, behind the belt (out of the OAK-D's view if possible): calls **"off"** when the strip leaves the belt.
- **PC** presses the markers (`mark_events.py`) on each event.

**Labels:** `dist_<ctrl>_r<n>`: `dist_pid_r1`, `dist_smc_r1`, `dist_adrc_r1` (a repeated run: next `r<n>`).

**Per run** (before: robot at x0, controller selected and checked, `est OK`, tether, safety key in with its clip on KEY,
e-stop released, FTMS terminal, battery >= 25.3 V noted):
1. Robot `rec`: `ros2 run erdem_treadmill_tools run_recorder --ros-args -p label:=dist_pid_r1`
2. PC `oakd`: `record_oakd.py --run dist_pid_r1 --fps 120 --show --exposure <us> --iso <n>` (the values locked today in the preview)
3. PC `marks`: `python3 ~/erdem_jackal_ws/analysis/disturbance/mark_events.py --run dist_pid_r1`
4. PC console `e`. **KEY:** console START, speed up only to 1.0 km/h. PC `marks`: `s`.
5. Wait **20 s** at steady speed.
6. **3 mm:** KEY says "go", the placer lays the strip; PC `3` the moment it lies on the belt. Rear person "off" → PC `3o`.
7. Wait until the robot is back within **5 mm** (console) and at least **20 s**; then **6 mm** (`6` / `6o`), the same wait,
   then **10 mm** (`10` / `10o`).
8. 20 s after `10o`: **KEY: console STOP** (PC `x`). Belt stopped → PC `d` → Ctrl-C in `rec`, `oakd` and `marks` →
   e-stop ON.
9. Quick-look as in i) (`supervisor events`, `ABORT CHECK`).

**Abort rules: unchanged** (KEY first, then the stop order above): |x| > **10 cm** (**ADRC: 15 cm**), |y| > **2 cm**, visible
oscillation, `est INVALID`, the console alarm, `COMMAND BUT NO WHEEL MOTION`. Also abort if a strip **folds, jams or does
not pass under both wheels**. After an abort (PC `a`), no further strips with that controller today.

**RViz closed during all belt runs (11 Nov); config `docs/rviz/belt_runs.rviz` is for later tests.**

## k) Fixed faster runs: 1.5 km/h, then 2.0 km/h (decided by Erdem, 11 Nov; profile tuned, no parameter changed)

Order: **1.5 km/h**: tuned PID, SMC, ADRC; then **2.0 km/h** in the same order. **PID first at each speed; continue only if
the PID run is clean** (quick-look as in i), no abort, `supervisor events 0`). One run each. Labels `fast15_<ctrl>_r1`,
`fast20_<ctrl>_r1`. Runs as in g), with `--belt-kmh 1.5` (or 2.0); KEY speeds up only, to the speed the window says; OAK-D
with the locked `--exposure` / `--iso`. Abort rules unchanged: x 10 cm (**ADRC 15 cm**), y 2 cm, KEY first.

> **Decided by Erdem (11 Nov):**
> - **2.0 km/h: kept.** `protocol_steps` accepts 2.0 since 11 Nov (tools synced + rebuilt on the robot first). The fault-walk
>   envelope (walk 1.5 s) ends at 0.5 m/s: at 0.556 m/s an estimate fault with a key pull >= 2.0 s after the alarm ends 2.4 cm
>   past the rear end, a pull at 0.5 s with a fast key ramp 8 cm into the hood (safe for 1.0-1.5 s). **Accepted, with: the tether
>   stays on for every 2.0 km/h run, and a second person stands ready to catch the robot at the hood / rear.**
> - **ADRC at 1.5 / 2.0 km/h: kept** (supersedes the 9 Nov "ADRC 1.0 km/h only" rule): the belt-start peak barely depends on
>   belt speed, and ADRC ran clean at 1.0 km/h today. Sim worst lag case −142 / −144 mm (nominal −114 / −116) against the 15 cm
>   abort. **Condition: if the quick-look belt-start peak of `fast15_adrc_r1` is beyond −130 mm, skip ADRC at 2.0 km/h.**

Sim (seed 1, nominal / sysid upper lag case; `treadmill_matlab design/fast`), the same at 1.5 and 2.0 km/h except |v|:

| | Tuned PID | SMC | ADRC |
|---|---:|---:|---:|
| Belt-start x peak [mm] | −38 / −50 | −55 / −69 | −114 / −143 |
| Console STOP x peak [mm] | +38 / +49 | +54 / +69 | +115 / +145 |
| Peak \|v_cmd\| at 1.5 / 2.0 km/h [m/s] (limit 1.0) | 0.56 / 0.70 | 0.53 / 0.66 | 0.54 / 0.68 |
| Peak command acceleration [m/s²] (limit 1.9) | 0.89 | 0.74 | 0.33 |

## l) Random speed changes by hand (decided by Erdem, 11 Nov; profile tuned)

Erdem changes the belt speed by hand, **up and down, within 0.5-2.0 km/h**, holding each level **at least ~10 s**, about
2-3 min per run. Order tuned PID, SMC, ADRC; labels `rand_<ctrl>_r1`. **Rule exception, section l) only:** the "console
up-steps only" rule is lifted (speed decreases allowed). The run still ends with console **STOP** (never by speeding down),
and every other rule and the abort rules are unchanged: x 10 cm (**ADRC 15 cm**), y 2 cm, KEY first. At 2.0 km/h the tether
and the second person of k) apply here too.

1. Robot `rec` (`run_recorder`, label `rand_pid_r1`), PC `oakd` (locked exposure / ISO), PC `marks`:
   `python3 ~/erdem_jackal_ws/analysis/disturbance/mark_events.py --run rand_pid_r1`. No `protocol_steps` (no setpoint steps).
2. Console `e`; KEY: START to 1.0 km/h (PC `s`). Then each change: PC types the new speed as `v<kmh>` (e.g. `v1.5`; not
   `10`, which is the 10 mm strip shortcut) and Enter when the console is pressed.
3. **First down-step: tuned PID, only 0.5 km/h** (e.g. 1.5 → 1.0). Quick-look the x peak and the belt-speed estimate slope
   before larger down-steps. Why: the belt's deceleration on a console decrease is uncertain: −0.2 m/s² (wheels + lidar,
   28 Oct) or ~−2 m/s² (`FAULT_BEHAVIOUR.md`). Sim, 2.0 → 0.5 km/h: at −0.2 the x peak equals the belt-start peak; at −2 it is
   **+183 / +227 mm (PID), +195 / +239 mm (SMC), +227 / +271 mm (ADRC)**, past the x abort, with the command at v_min and
   a_max. If the decrease is fast: down-steps **<= 0.5 km/h** for PID / SMC, **none for ADRC**.
4. End: console STOP (PC `x`), belt stopped → `d`, Ctrl-C in `rec`, `oakd`, `marks`, e-stop ON; quick-look as in i).

Afterwards: the belt speed is in the bag as **`/treadmill/state`** (FTMS, ~1 Hz, stamped on the lab PC; `speed_target` and
`speed`, the console's ramped value, up to 11 % low and lagging; recorded only, never an input), and as the robot's own
**`/treadmill/estimate` v_b_hat** (100 Hz) and the wheel speed. The `marks` CSV gives the PC time of each change.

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
