# Timing fix on the robot: procedure with a rollback for every step (prepared 10 Nov 2026)

**Approval.** The lab approved the timing fix on **10 Nov 2026**. The approval covers:
- the lidar's time-source setting;
- linuxptp on the robot;
- "the Hesai driver timestamp parameter in the Clearpath config".

**Campaign rules (11 Nov 2026).** The 0.19 s is an effective lag between wheel-derived and lidar-derived motion, not a
confirmed clock offset.
- **EKF:** `lidar_time_offset` stays **0.19 s** for every belt run of this campaign, whatever the floor test gives. Step E
  records the floor value as a measurement only and does not change the EKF. Why: 0.19 s was validated on the belt, all
  tuning assumed it, and a lower value could bring back the 1.7 Hz oscillation.
- **Gate for P / D on the lab day:** both are needed, else no PTP and no driver change:
  1. the floor test shows a clear, frequency-independent offset of the lidar time line: Q PASS, G < −0.03 s with
     `cmd->lidar_point` < −0.010 s, and the pure-delay check present and PASS (`SOURCE FIX (campaign gate): OPEN ...`);
  2. the lab confirms the driver file in the owner's `~/colcon_ws` (R2).
  The optional "PTP only for the ~3 ms jitter" in step G does not apply in this campaign.

**Approval scope check (step R2 decides it).** Clearpath 2.9 does not launch the Hesai driver. In
`clearpath_config/sensors/types/lidars_3d.py` the Hesai entry is URDF-only (`launch_enabled` is forced `False`), and only
`frame_id` / `device_ip` / `port` are mapped. On this robot, `pros01_bringup hesai_xt32.launch.py` in `~/colcon_ws` starts
`hesai_ros_driver` (28 Oct read-only check). The driver reads its YAML from `config_path` or, without it, from
`<driver source dir>/config/config.yaml`. That file is the owner's workspace, not the Clearpath config.
- If R2 shows the parameter in `/etc/clearpath` (robot.yaml / generated config): it is covered, go on.
- If R2 shows it in `~/colcon_ws/...`: **ask the lab to confirm that this file is covered before step D.**
  - Without that confirmation, skip D, and with it P (PTP without D changes no stamp).
  - The EKF offset stays as it is.

**Other users.** After the change the robot must work the same for everyone else. That means:
- the robot's system clock is never set by our units (ptp4l is master-only with software time stamps; no phc2sys in the default variant);
- every other topic, rate, frame and IP stays the same;
- the cloud stays on the robot PC's time line. Verified by the age check V1, and again after a full power cycle (V3).

Any failure means rollback of that step.

Every robot change is logged in `~/CHANGES_BY_ERDEM.md` with the template at the end of this file.

## What we would change, exactly

| What | Where | From | To |
|---|---|---|---|
| Hesai driver time source | `lidar[0].driver.use_timestamp_type` in the YAML the driver loads: `config_path` if the launch passes one, else `<PROJECT_SOURCE_DIR>/config/config.yaml` of the robot's HesaiLidar_ROS_2.0 checkout (R2 prints the path) | `1` (receive time) | `0` (lidar time) |
| Lidar clock source | XT32 web page, time synchronisation | as found (R5, photo) | PTP: IEEE 1588v2, domain 0, UDP/IPv4, E2E |
| PTP master | new: `/etc/linuxptp/erdem-lidar-ptp4l.conf`, `/etc/systemd/system/erdem-ptp4l-lidar@.service`, package `linuxptp` | none | ptp4l master on the lidar interface |
| EKF | `lidar_time_offset` in `~/erdem_jackal_ws/.../estimator_robot.yaml` (our workspace) | 0.19 | **unchanged, 0.19 in this campaign** (step E records the measurement only) |

**What the stamps mean (HesaiLidar_SDK_2.0, XT32 = protocol 6.1, `udp6_1_parser.h`):**
- `use_timestamp_type` 0: each packet's time is the lidar's own clock (packet tail, UTC date + microseconds).
- Any other value: the PC time when the packet was read from the socket (`lidar.h`: `recv_timestamp = GetMicroTimeU64()`
  right after `Receive`, system clock).
- **Header stamp:** `frame_start_timestamp`, the first packet of the 100 ms frame, i.e. scan start.
- **Per-point `timestamp` field:** the time of its packet (about 0.4 ms groups). The time including per-channel firing offsets is not published.

On the robot's own clouds (bags of 26 Oct and 2 Nov):
- first point − stamp: 0.0 ms;
- last point − stamp: 99.9 ms;
- recorder receive − stamp: 102–105 ms;
- packet times come in bursts (2 µs apart, gaps up to 2.4 ms): **receive time, on the robot PC clock, within ~3 ms of the
  firing.**

**So PTP + `use_timestamp_type 0` changes the cloud stamps by ~1–3 ms (jitter), not by 0.14 s.** See the README for what that
means for the 0.19 s offset, and the gate in step G.

## R. Read-only checks (no change; ~10 min)

R1–R4: `bash ~/erdem_jackal_ws/analysis/timing_fix/readonly_checks.sh`, which writes a report to `~/erdem_jackal_data/timing_fix/readonly_<time>.txt`.

- **R1:** clocks (`timedatectl`, `chronyc tracking`), architecture (`dpkg --print-architecture`: the prepared .deb is amd64),
  disk space (two floor bags with clouds ~1.3 GB each), whether linuxptp is already installed or running.
- **R2:**
  - which process and unit runs `hesai_ros_driver_node`, its command line, the compiled-in source path, the launch file;
  - every YAML with `use_timestamp_type`, with the current value (expected `1`);
  - the git state of the driver checkout;
  - the robot.yaml lidar section.
- **R3:**
  - the lidar IP and the interface toward it (`ip route get`), whether it is a bridge;
  - `ethtool -T` (hardware/software time-stamping capabilities, PHC index), `/dev/ptp*`;
  - the other hosts on that segment.
- **R4:** message age per topic for 15 s (`age_probe.py`; read-only subscriber).

Expected from the bags:
- cloud 100–106 ms;
- joint_states < 1 ms;
- imu_0 15/30 ms;
- bms < 1 ms.

**R5 (by hand):** open the lidar web page from the lab PC (`http://<lidar ip>`, same wired segment).
- Photograph the settings and status pages; the photo is the rollback record.
- Note the time-source setting and the PTP status shown (free run / tracking / locked, as the firmware labels it).
- **Change nothing.**

**MCU time stamps (answer to "host receive or device time"; from the bags, R4 confirms live):**
- **joint_states:** host time. Stamps come exactly 20.00 ms apart (std 0.04 ms) from the ros2_control update and are published 0.1 ms later. The stamp is the
  host's read time, so the MCU sampling-to-host latency is invisible.
- **imu_0:** host time. The stamp intervals jitter like the arrival times (std 7.1 ms), and each message is published 15 or 30 ms after its stamp.

Neither stream carries the MCU's own sampling time.

## B. Floor test "before" (I run the motion; ~10 min)

Clear floor, at least 1.5 m in front of and behind the robot (linear_steps returns to the start; the largest step travels
0.4 m), lab PC in sim_mode is not needed. On the robot:

```
ros2 run erdem_treadmill_tools sysid --ros-args -p profile:=linear_steps -p step_speeds:="[0.05, 0.08, 0.10, 0.20]" \
    -p extra_topics:="['sensors/lidar3d_0/points']" -p dry_run:=true          # check the profile, then without dry_run
python3 ~/erdem_jackal_ws/analysis/timing_fix/timing_offset_test.py ~/erdem_jackal_data/bags/sysid_linear_steps_<time> --label before
```

Q must PASS (else repeat the steps). Note G, S, the effective lag (EKF convention; a measurement only) and the
`SOURCE FIX (campaign gate)` line.

## G. Gate: is there anything to fix at the source?

From `timing_before.txt`:

- **GATE PASS (|G| ≤ 0.03 s):** the lidar and the wheels agree on the floor.
  - The lidar stamps are right, and PTP cannot change the 0.14 s.
  - **Recommendation: stop here. Do not install PTP for timing reasons** and do not touch the driver.
  - Go to step E with the belt check only.
- **G < −0.03 s and `cmd->lidar_point` < −0.010 s:** the lidar's time line is ahead of the command. That is impossible
  physically, so the lidar chain is wrong. Do P, D, V **only if the pure-delay check also PASSes (frequency-independent)
  and the lab has confirmed the driver file** (campaign rules); otherwise stop here and tell Erdem.
- **G < −0.03 s, C passes:**
  - With S PASS and R2 showing receive-time mode, the lidar is on the PC clock, so the wheel / MCU line is late. That is not fixable at the source; go to E.
  - PTP only for the ~3 ms jitter: not in this campaign (campaign rules above).
- **G > +0.03 s:** the lidar is late. Look at the cloud age (R4) and the driver CPU first; no PTP.

## P. PTP master on the robot (~15 min)

P1–P4 each need `sudo`; each has its own rollback.

**P1. Install linuxptp (offline .deb, prepared on the lab PC).**
- **File:** `~/erdem_jackal_data/timing_fix/debs/linuxptp_4.0-1ubuntu1.1_amd64.deb`, sha256 `4fdcbb6a67a2260ea6312c6e25bf03edbd206146d65242c50f3f8bc62378cc20`.
- **Depends:** libc6 only. Installing enables no service: postinst touches only `timemaster`, and only if it was already enabled.
- **Do not enable the packaged `phc2sys@.service`.** It runs `phc2sys -w -s %I`, which steers the system clock from the NIC.

```
scp ~/erdem_jackal_data/timing_fix/debs/linuxptp_4.0-1ubuntu1.1_amd64.deb robot@<robot>:~/erdem_jackal_data/timing_fix/
sha256sum ~/erdem_jackal_data/timing_fix/linuxptp_4.0-1ubuntu1.1_amd64.deb      # must match
sudo apt install ~/erdem_jackal_data/timing_fix/linuxptp_4.0-1ubuntu1.1_amd64.deb   # (or: apt install linuxptp with internet)
systemctl list-unit-files 'ptp4l*' 'phc2sys*' 'timemaster*'                       # all disabled
```

Rollback: `sudo apt purge linuxptp` (removes `/etc/linuxptp/ptp4l.conf`, `timemaster.conf` and the binaries).

**P2. Our config and unit.**

```
sudo cp ~/erdem_jackal_ws/analysis/timing_fix/ptp/erdem-lidar-ptp4l.conf /etc/linuxptp/
sudo cp ~/erdem_jackal_ws/analysis/timing_fix/ptp/erdem-ptp4l-lidar@.service /etc/systemd/system/
sudo systemctl daemon-reload
```

Rollback:

```
sudo rm /etc/linuxptp/erdem-lidar-ptp4l.conf /etc/systemd/system/erdem-ptp4l-lidar@.service && sudo systemctl daemon-reload
```

**P3a. Start the master (software time stamps; default).** `<if>` is the interface from R3. If it is a bridge, use the bridge name: software time stamps work on a bridge.

```
sudo systemctl start erdem-ptp4l-lidar@<if>
journalctl -u erdem-ptp4l-lidar@<if> -n 30 --no-pager        # expect: "assuming the grand master role", port 1: ... to MASTER
sudo pmc -u -b 0 'GET PORT_DATA_SET'                         # portState MASTER
sudo pmc -u -b 0 'GET TIME_PROPERTIES_DATA_SET'              # currentUtcOffset 37
```

Rollback: `sudo systemctl stop erdem-ptp4l-lidar@<if>`.

Enable at boot only after V passed (step V4): `sudo systemctl enable erdem-ptp4l-lidar@<if>`.

Rollback: `sudo systemctl disable --now erdem-ptp4l-lidar@<if>`.

**P3b (optional, hardware variant; not recommended for this purpose).** Use it only if `ethtool -T <if>` lists `hardware-transmit`,
`hardware-receive`, `hardware-raw-clock` and a PTP Hardware Clock, and the interface is not a bridge.
1. Set `time_stamping hardware` in `/etc/linuxptp/erdem-lidar-ptp4l.conf`.
2. Install `ptp/erdem-phc2sys-lidar@.service` (direction system clock → PHC) and start it after ptp4l.

Rollback: stop / disable / remove that unit and set `time_stamping software`.

**P4. Lidar web page: time source → PTP.**
- Settings to match ptp4l: IEEE 1588v2, domain 0, UDP/IPv4, E2E delay. The labels depend on the firmware; set the ones that exist and leave the rest.
- Save, then watch the status page until it shows locked: usually well under a minute.
- Check `journalctl -u erdem-ptp4l-lidar@<if>`: a Delay_Req from the lidar shows that it is talking to the master.

Rollback: set the time source back to what the R5 photo shows and save.

## D. Driver time source (only after P4 shows locked; ~5 min)

File F = the path printed by R2. Back it up, change one value, restart the driver's unit (from R2).

```
cp F F.bak-erdem-$(date +%Y%m%d)
sed -i -E 's/^(\s*use_timestamp_type:\s*)1\b/\10/' F
diff F.bak-erdem-$(date +%Y%m%d) F                    # exactly one line: use_timestamp_type 1 -> 0
sudo systemctl restart <driver unit from R2>
```

If the driver's unit is `clearpath-sensors`, the restart also restarts the ZED (it crashed twice on 19 Oct after restarts:
`sudo systemctl restart clearpath-sensors` brings it back).

Rollback: `cp F.bak-erdem-<date> F && sudo systemctl restart <driver unit>`.

The driver reads the YAML at start: nothing is rebuilt, and nothing else in `~/colcon_ws` is touched.

## V. Verify (~15 min)

- **V1 (standing still, 1 min after D):**
  1. Run `python3 ~/erdem_jackal_ws/analysis/timing_fix/age_probe.py`.
  2. The cloud age must be **95–130 ms** and the cloud stamp-interval std **≤ 0.5 ms** (lidar time is regular; it was ~0.4 ms of receive jitter before).
  3. If the age is ~37 s or −37 s, the lidar reads PTP time as TAI against UTC (or the reverse):
     - roll back D;
     - try the lidar's UTC/TAI option if its page has one, else `utc_offset 0` in the ptp4l config (restart the unit) and repeat D / V1.
  4. If it is any other value: roll back D, then P4.
- **V2 (floor test "after", the same steps as B):**

  ```
  python3 ~/erdem_jackal_ws/analysis/timing_fix/timing_offset_test.py <bag> --label after --compare ~/erdem_jackal_data/timing_fix/timing_before.json
  ```

  Pass:
  - Q, S and A pass;
  - C passes;
  - the cloud frame-interval std ≤ 0.5 ms.

  Fail: roll back D (then P4, P3).
- **V3 (power cycle, then other users):**
  1. Full robot power cycle (the lidar too).
  2. Run `age_probe.py` 2 min after boot: the cloud age is 95–130 ms. Before the lidar locks after boot, its clock free-runs, so this checks that the boot order is fine.
  3. Run `ros2 topic hz` on the cloud: 10 Hz.
  4. Check the frame ids and the TF (`ros2 run tf2_ros tf2_echo base_link lidar3d_0_laser_link`) are as before.

  Fail: roll back D and P3 (disable).
- **V4:** enable the ptp4l unit at boot (`sudo systemctl enable erdem-ptp4l-lidar@<if>`), then repeat V3 once.

## E. EKF lidar_time_offset: stays 0.19 s in this campaign (measurement only)

The EKF needs the offset of the **header stamp**, which is the scan start. With exact stamps the floor value would be about
+0.05 s (mid-scan), not 0. **In this campaign the EKF is not changed** (campaign rules at the top): `lidar_time_offset` stays
**0.19 s** for every belt run, whatever the floor test gives, also after P / D / V.

1. **Record, do not apply:** note the effective lag from `timing_before.txt` (and `timing_after.txt` if P / D / V ran) in the
   run table as a measurement. Do not edit `estimator_robot.yaml`. Check on the robot:
   `ros2 param get /treadmill_ekf lidar_time_offset` → 0.19.
2. **Belt check (first belt run, tuned PID, 1.0 km/h):** quicklook's `WATCH timing` line, the lidar x line at 1.2–2.2 Hz, must stay **≤ 5 mm**.
   - Calibration: G2 on 28 Oct with the 1.67 Hz cycle gave 9.4 mm; G2c 0.9 mm; 2 Nov 0.7 mm.
   - Also check the belt-speed estimate std ≤ 15 mm/s.
   - **Record:** `timing_offset_test.py <run> --lidar pose --windows <steady part>` gives the belt value directly (the 28 Oct
     method; +0.187 s on G2). A measurement, next to the floor value.
3. **If the line is above 5 mm with 0.19:** note it, check `lidar_time_offset` is 0.19 on the running node, and tell Erdem
   before the next run. Do not try other values on the lab day.

Floor and belt can differ legitimately. On 28 Oct the lidar was ahead of the wheels by −20 to +67 ms at 0.5 Hz but 170–240 ms
at 1.75 Hz (cross-spectrum phase), so part of the 0.19 s may be belt dynamics, not a clock offset (README). `belt_interaction.py`
tests that offline on the OAK-D belt speed.

## Template for ~/CHANGES_BY_ERDEM.md (one entry per step actually done)

```
<date -u>: TIMING FIX step <R|P1|P2|P3a|P4|D|V> - approved by the lab on 10 Nov 2026 (lidar time source, linuxptp, Hesai
driver timestamp parameter).
  What:     <exact change, e.g. "use_timestamp_type 1 -> 0 in <file F>", "installed linuxptp 4.0-1ubuntu1.1 (offline .deb,
            sha256 4fdcbb6a...)", "erdem-ptp4l-lidar@<if> started / enabled", "lidar web page: time source <old> -> PTP">
  Why:      effective lag of 0.19 s between wheel-derived and lidar-derived motion on the EKF's time line (28 Oct); the
            floor test before the change gave G = <value> s (timing_before.txt); campaign gate OPEN and lab confirmation of
            the driver file: <yes / who>.
  Backup:   <F.bak-erdem-<date> / photo of the lidar page / none needed>
  Rollback: <exact command(s) from PTP_PLAN.md for this step>
  Check:    <age_probe / timing_after / V3 result>; other users: system clock not touched (ptp4l master-only, software time
            stamps), cloud topic / rate / frame unchanged, cloud age <value> ms.
```
