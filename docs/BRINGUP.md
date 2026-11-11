# First real-robot station keeping on the running treadmill (j100_0948)

Turkish copy: `docs/BRINGUP_TR.txt` (also on the desktop as `BRINGUP.txt`). Fault behaviour: `docs/FAULT_BEHAVIOUR.md`.
The robot rules of `docs/LAB_DAY.md` apply. Every robot motion is started by hand by the operator.

**Roles, all the time.** KEY: one person at the treadmill safety key, hand on it, eyes on the robot. Does nothing else.
PC: one person at the PC (console, recorder, gates), with the Jackal joystick within reach. Nobody on the belt while the robot or the
belt moves. Robot e-stop within reach of KEY.

**Abort (any gate), immediately:** |x error| > 10 cm, |y error| > 5 cm, visible oscillation, an estimate fault (console
`est INVALID`), or the console alarm `!!! PULL THE SAFETY KEY !!!`.
Abort action: **KEY pulls the safety key first.** PC does NOT press `d` while the belt still runs (the robot would stand still and
the belt would carry it off). While the estimate is valid the controller follows the belt down. Once the belt has stopped, PC presses
`d`. Joystick only if the robot heads for an edge.
Note on y: belt 0.50 m, robot 0.43 m, so **3.5 cm clearance per side**. The supervisor faults at |y| ~ 3.0 cm (5 mm margin, yaw 0)
and warns at 2.0 cm, so the 5 cm abort is never reached on the belt. In practice treat **|y| > 2 cm (supervisor warning) as abort**.

Parameters today: gains longitudinal wn 1.0 / zeta 0.9 (kp_x 1.8, ki_x 1.0), lateral wn 1.0 / zeta 0.8; |v| <= 0.7 m/s,
|w| <= 0.5 rad/s, a <= 0.5 m/s^2; fault walk 1.5 s then ramp 0.5 m/s^2; belt 1.40 x 0.50 m (measured); setpoint x0 = +0.03 m.
Hood (console) distance still to be measured: the supervisor assumes the hood at the belt front edge (x = +0.70).

**Belt speed changes (measured 28 Oct): UP-STEPS ONLY until the controller is validated.** Console speed increases ramp at
+0.10 m/s^2. Console speed DECREASES are sharp (~-2 m/s^2, about 1 s even for small steps), faster than the robot can follow
(a_max 0.5): **never press speed-down with the robot on the belt.** The belt comes down only with the console **STOP** (-0.14 m/s^2)
or, in an abort, the safety key (~-0.44 m/s^2). Sim calibration values: accel 0.10, console decrease ~2, console stop 0.14,
key ~0.44 m/s^2 (treadmill.yaml comment; sim still 0.5 symmetric).

**Belt speed limit: never exceed 1.8 km/h on the console until `v_max` is raised (FTMS reads up to 11 % low).** The console value is
not the belt speed (lab_results_20261028.md section 5): 1.8 km/h can really be ~0.56 m/s. On 28 Oct "2.7 km/h" was really 0.79 m/s, above
`v_max` 0.7: the command saturated and the x error reached -212 mm.

**Robot e-stop (`/j100_0948/platform/emergency_stop`).** Console `e` is refused while it is active or before its state is known; the
console shows `ROBOT E-STOP` and prints the reason. Pressed while engaged: integrators frozen, command held at zero; the wheels stop, so
on a running belt the robot is carried back. After the release the controller restarts by itself: integrators reset, output from the
current wheel speed. The topic comes at ~1 Hz, so the controller can see a change up to ~1 s late. Console `COMMAND BUT NO WHEEL MOTION`
(yellow): the controller has commanded > 0.05 m/s for > 1 s with the wheels still, so something other than the e-stop is stopping them
(`platform/safety_stop`, motors, a stall): treat it as an abort. Active on the robot only after the next P1 sync.

**KEY timing (fault walk 1.5 s, FAULT_BEHAVIOUR.md envelope):** with the key at ~0.44 m/s^2, any pull 0.5-2 s after the alarm
keeps the robot on the belt at every speed up to 0.5 m/s. Pull on the alarm without hesitating, but not before it. A pull later than
~2 s at 0.5 m/s (~2.5 s at 0.3) lets the belt carry the robot off the rear: **a slack tether from the robot to the treadmill
handrail is attached for every gate with the belt running** (slack enough not to pull the robot during station keeping, short
enough to stop it before its rear wheels leave the belt).

## 0. Environment

PC terminals (zenoh client to the robot's router). Find the robot first: since 11 Nov it is on the lab Wi-Fi "aksoy-lab"
(NM profile lab-wifi-new) at 192.168.1.110 (DHCP; 192.168.1.6 on the old lab network until 28 Oct):

    ping -c 3 cpr-j100-0948 || ping -c 3 cpr-j100-0948.local      # or the router's DHCP list; ssh robot@<ip> hostname -> cpr-j100-0948
    export ROBOT_IP=192.168.1.110                                  # the address found above (11 Nov)
    source /opt/ros/jazzy/setup.bash && source ~/erdem_jackal_ws/install/setup.bash
    export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0
    export ZENOH_CONFIG_OVERRIDE="mode=\"client\";connect/endpoints=[\"tcp/$ROBOT_IP:7447\"]"

Robot: one tmux session, windows `est`, `ctl`, `rec`, `chk`:

    ssh robot@$ROBOT_IP
    tmux new -s erdem          # reattach: tmux attach -t erdem ; new window Ctrl-b c ; switch Ctrl-b <n>
    # in every window:
    source /etc/clearpath/setup.bash && source ~/erdem_jackal_ws/install/setup.bash && export ROS_LOG_DIR=~/erdem_jackal_data/ros_log

## Pre-gates (no motion of the robot on the belt)

**P0, sim validation on the PC (done before the lab day, repeat after any change):**

    sim_mode && cd ~/erdem_jackal_ws && python3 analysis/robot_bringup/validate_robot_launch.py --case dropout

Pass: every line `PASS` except the dropout "stayed on the belt" line. That one fails by design with the sim's 0.5 m/s^2 belt
stop (FAULT_BEHAVIOUR.md). Abort: any other FAIL.

**P1, sync and build on the robot**: only after the go (item 8, LAB_DAY "Sync and build", with
`--packages-up-to erdem_treadmill_control erdem_treadmill_estimator erdem_treadmill_tools`), logged in `~/CHANGES_BY_ERDEM.md`.

**P2, twist_mux and the safety key (robot OFF the belt):**

    # robot, window chk, read-only: the controller's input must be 'external' cmd_vel, priority 1, timeout 0.5
    cat /etc/clearpath/platform/config/twist_mux.yaml 2>/dev/null || ros2 param dump /j100_0948/twist_mux | grep -A3 external

Pass: `topics.external.topic: cmd_vel`, `priority: 1` (joy 10, marker 8, rc 12), `timeout: 0.5`. Abort: anything else (stop and
decide on the PC). Safety key: **measured 28 Oct, ~-0.44 m/s^2** (> 0.2), so `fault_walk_time` was set to 2.0 s in `control_robot.yaml`;
`fault_walk_time` was then set to 1.5 s (envelope). Nothing to do here unless the key or the treadmill changed.

**P3, battery >= 50 %**: `ros2 topic echo --once /j100_0948/platform/bms/state | grep -E "percentage|voltage"`.

## Start the stack (in this order)

Robot, window `est`, estimator live (publishes `/treadmill/estimate`, no TF into the robot tree, latency summary every 10 s
and per-scan CSV in `~/erdem_jackal_data/estimator/latency_<time>.csv`):

    systemctl is-active clearpath-sensors          # ZED driver up? note it (latency is compared with / without the ZED)
    ros2 launch erdem_treadmill_estimator estimator_robot.launch.py auto_capture_delay:=-1

Robot, window `ctl`, controller + supervisor (start DISENGAGED; the supervisor publishes nothing until engaged):

    ros2 launch erdem_treadmill_control control_robot.launch.py

PC terminal 1, FTMS logger publishing `/treadmill/state` onto the robot graph (recording and console checks only):

    $(ros2 pkg prefix erdem_treadmill_ftms)/lib/erdem_treadmill_ftms/ftms_logger.sh --zenoh tcp/$ROBOT_IP:7447

Robot, window `chk`, live belt-data guard (estimator, controller and supervisor must not subscribe to belt data):

    for n in lidar_localizer treadmill_ekf controller_node safety_supervisor; do ros2 node info /$n | sed -n '/Subscribers/,/Publishers/p'; done \
      | grep -iE 'treadmill/state|treadmill/cmd_|ftms|TreadmillState' && echo "BELT GUARD VIOLATION: STOP" || echo "belt guard clean"

PC terminal 2, console (`r` reference + estimator reset, `e` engage, `d` disengage, `x` reset fault; push keys are refused on the
real robot):

    ros2 run erdem_treadmill_tools station_keeping_console --ros-args -p robot_ns:=j100_0948

PC terminal 3, teleop fallback (the joystick is primary; this one publishes on joy_teleop, priority 10, so it overrides the
controller and ends a fault walk; do NOT use erdem_jackal_teleop keyboard_teleop, which publishes on the controller's own input):

    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/j100_0948/joy_teleop/cmd_vel -p stamped:=true -p speed:=0.15

Robot, window `rec`, one bag per gate (Ctrl-C stops and verifies the bag; add `-p raw_lidar:=true` for an offline replay, ~2 GB/min):

    ros2 run erdem_treadmill_tools run_recorder --ros-args -p label:=g0

## Live RViz on the PC (optional, light on the Wi-Fi)

The robot runs `viz_relay`: a downsampled cloud (~1.1k points), markers and its own TF branch (`viz/treadmill -> viz/base_link`
on `/treadmill/viz/tf`), all on `/treadmill/viz/*`, 5 Hz. Nothing is added to the robot's TF tree. RViz on the PC subscribes only
to these: 0.070 MB/s (sim, belt running at 0.30 m/s, 2 Nov 2026, `analysis/robot_bringup/results/viz_check_20261102_belt030.txt`; target < 0.5 MB/s). It shows the belt,
the warn (yellow) / fault (red) footprint limits, the setpoint (blue), the robot (green / orange / red), the fault-walk envelope at
the current belt speed (orange band) and a text with x / y / yaw error, vb_hat, modes and supervisor state.

Robot, window `viz` (separate from `est`, so it can be stopped on its own; `estimator_robot.launch.py viz:=true` also starts it):

    ros2 run erdem_treadmill_tools viz_relay --ros-args -p robot_ns:=j100_0948

PC terminal 4 (zenoh environment from section 0; the remap keeps RViz on the relay's TF topic only):

    rviz2 -d $(ros2 pkg prefix erdem_treadmill_tools)/share/erdem_treadmill_tools/rviz/treadmill_robot.rviz \
          --ros-args -r /tf:=/treadmill/viz/tf -r /tf_static:=/treadmill/viz/tf_static

**Check before G0 (done 28 Oct 15:20 UTC: +1.3 ms p95, 0.105 MB/s, lab_results_20261028.md section 7; repeat after changes):**
* Bandwidth, PC: `for t in cloud markers tf; do timeout 12 ros2 topic bw /treadmill/viz/$t; done`. Pass: total < 0.5 MB/s.
* Estimator latency, robot: note the `est` window's 10 s summary lines for 60 s with the `viz` window stopped, then 60 s with
  `viz_relay` running and RViz connected. Pass: latency p95 rises by < 3 ms and stays < 50 ms. Otherwise run the relay with
  `-p rate:=2.0`, or not at all.

## Gates (each needs PASS before the next; at any abort criterion: abort action above, then stop for the day or fix on the PC)

**G0, estimator live, belt stopped, robot at the mark, 2 min.** Robot placed by hand on the x0 tape and the centre line, facing the
console. Belt off. Nobody touches the robot or the treadmill. Recorder `label:=g0`. Console `r` (reference + estimator reset;
refused if `/treadmill/state` shows the belt running or the robot moving). Watch 2 min.
Tether: attach the slack tether to the handrail before G2 (belt running).
Pass: console `est OK` for the full 2 min; x within 1 mm of +0.030, y within 1 mm of 0; `est` window latency p95 < 50 ms, valid
100 %. Abort: `est INVALID`, any drift > 2 mm, latency p95 >= 50 ms (then source_voxel 0.03 is the fallback, decided on the PC).
Drift (defined 2 Nov 2026, after G0): distance of the 1 s moving average of the estimate from its mean over the first 2 s of the gate; abort if > 2 mm. Distance from the setpoint is a separate criterion, only for engaged gates, and is to be set from measured noise (RMS or 3σ).

**G1, engage with the belt at 0.** Recorder `label:=g1`. Console `e` (refused outside +-15 cm / +-8 cm / +-20 deg of the setpoint).
60 s. Pass: the robot stays put: |x err| < 1 cm, |y err| < 1 cm, no audible / visible wheel hunting, `sup normal`. Abort: criteria
above. At the end, `d`.

**G2, belt 0.278 m/s (1.0 km/h), 30 s.** Tether attached. Engaged (`e`), recorder `label:=g2`. KEY's other hand starts the belt on the console
at 1.0 km/h. 30 s at speed. Pass: |x err| < 5 cm, |y err| < 2 cm, no oscillation, `sup normal`, belt-speed estimate within
0.03 m/s of FTMS. Then the belt is stopped with the console **STOP** (not speed-down, not the key) while the robot stays engaged
and follows it down, then `d`.

**G3, belt 0.3 / 0.4 / 0.5 m/s, 60 s each.** One recorder per speed (`label:=g3_030` ...). Up-steps only: 0 -> 0.3 -> 0.4 -> 0.5
on the console speed-up key with the robot engaged. Pass per speed: |x err| < 5 cm, |y err| < 2 cm, no oscillation, `sup normal`.
To go down (between speeds if needed, and at the end): console **STOP**, the robot engaged follows it to 0, then start again from 0.

**G4, step 0.3 -> 0.5 m/s (up-step only).** Recorder `label:=g4`. 30 s at 0.3, then one console step up to 0.5 (the belt takes
~2 s at +0.10 m/s^2), 60 s. Pass: peak |x err| < 10 cm during the step, settles within 10 s, |y err| < 2 cm. Then console **STOP**
(robot engaged follows it down), `d`. A down-step (0.5 -> 0.3) is NOT part of today: console decreases are ~-2 m/s^2.

## After each gate / end

* Bag check on the robot: `ros2 bag info ~/erdem_jackal_data/bags/run_<time>_<label>` shows estimate, control_debug, cmd_vel,
  platform/cmd_vel, joint_states, imu, odom, bms, supervisor_event, `/treadmill/state` with messages.
* ZED effect on the estimator latency: compare the `est` window summary lines with `ZED up` and `ZED down`. If the ZED is down and
  should be up, `sudo systemctl restart clearpath-sensors` is an operator decision.
* End: Ctrl-C in every window, `tmux kill-session -t erdem`, robot on the charger, PC `ros2 run erdem_treadmill_sim sim_kill`.

## Open items (not for today)

* IMU-based belt-slowing detection: end the fault walk when the accelerometer sees the belt decelerate (FAULT_BEHAVIOUR.md).
* Hood distance; sim belt ramp calibration (values above); lag of the belt-speed estimate under the key deceleration.
