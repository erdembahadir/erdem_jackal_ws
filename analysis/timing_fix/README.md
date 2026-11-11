# Timing fix preparation (10 Nov 2026; robot off, nothing on the robot changed)

Goal: find out on the next lab day, in under an hour, whether the 0.19 s has a source that can be fixed. The 0.19 s is an
**effective lag between wheel-derived and lidar-derived motion**, measured on the belt; it is not a confirmed clock offset.
The procedure, with a rollback for every step, is in `PTP_PLAN.md`; the lab sheets have a "timing fix" section at the start.
The lab approved the change on 10 Nov 2026 (lidar time source, linuxptp, Hesai driver timestamp parameter).

**Campaign rules (11 Nov 2026, apply to every belt run of this campaign):**
- **The EKF keeps `lidar_time_offset` 0.19 s, whatever the floor test gives.** The floor-test value is recorded as a
  measurement only. Why: 0.19 s was validated on the belt (G2c, 2 Nov), all controller tuning assumed it, and a lower value
  could bring back the 1.7 Hz oscillation of 28 Oct.
- **No PTP and no driver change on the lab day** unless the floor test shows a clear, frequency-independent offset of the
  lidar time line (`timing_offset_test.py` prints `SOURCE FIX (campaign gate): OPEN ...`) **and** the lab confirms the
  driver file in the owner's `~/colcon_ws`. Otherwise nothing at the source changes.
- `belt_interaction.py` (offline) checks from the OAK-D belt speed whether the belt speed changes when the robot
  accelerates, which would point to belt dynamics in the 0.19 s. Keep the OAK-D recording of every belt run for it.

## 1. How the Hesai driver is configured on this robot

- **Clearpath does not configure the driver.** Clearpath 2.9 (`clearpath_config 2.9.8`, `clearpath_generator_common 2.9.17` on this PC):
  - `HesaiLidar` in `clearpath_config/sensors/types/lidars_3d.py` is "URDF-only for now": `launch_enabled` is forced `False`.
  - Its parameter template maps only `hesai_driver.frame_id`, `hesai_driver.device_ip` and `hesai_driver.port`.
  - The generator has no Hesai launch.
  
  So robot.yaml cannot set the driver's timestamp mode.
- **On the robot,** `hesai_ros_driver` (HesaiLidar_ROS_2.0 in `~/colcon_ws`) is started by `pros01_bringup hesai_xt32.launch.py`
  (read-only check of 28 Oct; the unit that starts it was not inspected: `readonly_checks.sh` R2 finds it).
- **Config file:** the node loads one YAML, the `config_path` parameter if the launch passes it. Otherwise it loads `PROJECT_SOURCE_DIR/config/config.yaml`, compiled in as `PROJECT_PATH`
  (`node/hesai_ros_driver_node.cc`). It is read at start, so a change needs a driver restart, not a rebuild.
- **The field:** `lidar[0].driver.use_timestamp_type`. `0` uses the point cloud (lidar) timestamp; any other value uses the receive timestamp (the robot has `1`).
- **What the stamps are (HesaiLidar_SDK_2.0, XT32 = protocol 6.1, `UdpParser/include/udp6_1_parser.h`, `Lidar/lidar.h`):**
  - packet time = `recv_timestamp` (system clock, taken right after the socket read) in mode 1, the lidar's packet-tail time in mode 0;
  - header stamp = `frame_start_timestamp` = the first packet of the frame (scan start);
  - per-point `timestamp` field = the time of its packet (the firing-offset time is computed but not published).
- **On the robot's own clouds** (26 Oct and 2 Nov bags):
  - first point − stamp 0.0 ms, last point − stamp 99.9 ms;
  - recorder receive − stamp 102–105 ms;
  - packet times arrive in bursts (2 µs apart, gaps up to 2.4 ms): receive times, so **the stamps are already on the robot PC clock,
    within ~3 ms of the firing.**

## 2. What this means for the 0.19 s (effective lag, wheel-derived vs lidar-derived motion)

- **PTP will not remove it.** PTP + lidar time (`use_timestamp_type 0`) can move the cloud stamps by only the network/socket delay and jitter (~1–3 ms). It cannot remove a 0.14 s error, because there is no 0.14 s error in the cloud stamps.
- **Phase test on 28 Oct (G2 100–124 s and 131–141 s, G2c 40–90 s; only points with coherence ≥ 0.85).** How far the lidar is ahead of the wheels, from the cross-spectrum phase, depends on frequency:

  | Frequency | Lidar ahead of the wheels by |
  |---|---|
  | 0.5 Hz | −20 to +67 ms |
  | 1.0 Hz | 150–180 ms |
  | 1.75 Hz (the limit-cycle frequency) | 170–240 ms |

  A pure time offset gives the same delay at every frequency. This is suggestive, not proof: the coherence at low frequencies is weak and the windows are short.
- **Likely explanation:** a large part of the "0.19 s" is belt dynamics, not a clock error. The robot pushes against a compliant belt, and the 28 Oct notes saw the stopped belt move under the robot.
- **Which is why the floor test decides first** (rigid floor, broadband steps, raw cloud with per-point times, no localizer). Gate in `PTP_PLAN.md` step G:
  - if the lidar and wheels agree on the floor, nothing at the source needs fixing;
  - the EKF keeps 0.19 s in this campaign either way (campaign rules above); the floor value is a measurement.
- **The MCU streams are host-stamped** (bags; `age_probe.py` confirms live):
  - **joint_states:** the ros2_control loop at 20.00 ms intervals, published 0.1 ms later;
  - **imu_0:** stamped about when it arrives (interval jitter = arrival jitter), published 15/30 ms later.
  
  Neither stream carries the MCU's sampling time, so their transport delay is invisible in the stamps.
- **On the 26 Oct floor steps** (`sysid_linear_steps_*`, no cloud recorded):
  - cmd→wheel 0.148 / 0.182 s (= the MATLAB sysid tau + T);
  - cmd→imu 0.123 / 0.131 s, so the wheel speed is 20–50 ms behind the IMU.

## 3. Files

| File | What |
|---|---|
| `PTP_PLAN.md` | procedure R (read-only) → B (floor before) → G (gate) → P (PTP) → D (driver) → V (verify) → E (EKF), rollbacks, CHANGES template |
| `readonly_checks.sh` | robot, read-only: clocks, driver process / unit / launch / YAML, interface toward the lidar (`ethtool -T`), message ages |
| `age_probe.py` | robot, read-only subscriber: receive − stamp per topic, stamp-interval jitter (raw subscriptions; the cloud is not deserialized) |
| `timing_offset_test.py` | lags cmd→wheel / imu / lidar (point time and header stamp), per window, phase-delay check, criteria Q / C / S / GATE / A, the effective lag in the EKF's convention (measurement only), the campaign's `SOURCE FIX` gate line; `--lidar pose --windows` for belt runs; `--synthetic` self-check |
| `belt_interaction.py`, `test_belt_interaction.py` | offline: OAK-D belt speed (`tag_speed.csv`, aligned with `belt_video --bag`) against the robot's wheel acceleration; correlation, lag (belt follows robot > 0) and gain per segment (belt start / steady / steady around the x steps), per-event belt-speed change against quiet-window noise; verdict INTERACTION / NONE / UNCLEAR / INCONCLUSIVE; `--synthetic K` self-check |
| `timing_core.py`, `synth.py`, `test_timing_fix.py` | the analysis core (2D scan matching on the raw cloud, zero-phase band-pass, cross-correlation), a synthetic floor run with known delays, tests |
| `ptp/erdem-lidar-ptp4l.conf`, `ptp/erdem-ptp4l-lidar@.service`, `ptp/erdem-phc2sys-lidar@.service` | PTP master config (master only, software time stamps; parsed by ptp4l 4.0 here), units (phc2sys only for the optional hardware variant) |

**Also in this branch:**
- sysid `extra_topics` parameter, so the floor test records the raw cloud with the command;
- quicklook message ages (all stamped topics, the cloud header included, from the raw bytes) plus `WATCH timing` (lidar x line at 1.2–2.2 Hz; calibration 9.4 mm with the 28 Oct cycle against 0.7–0.9 mm without).

**Offline package (not in git):** `~/erdem_jackal_data/timing_fix/debs/linuxptp_4.0-1ubuntu1.1_amd64.deb`, sha256
`4fdcbb6a67a2260ea6312c6e25bf03edbd206146d65242c50f3f8bc62378cc20`, depends on libc6 only.

## 4. Checks done here

- **Synthetic run** (known delays, rotating 10 Hz lidar, per-packet times; `pytest analysis/timing_fix`, 15 tests with the
  campaign gate and the belt-interaction checks):
  - wheel→lidar (point) +0.005 s for true 0, −0.136 s for −0.140;
  - effective lag (EKF convention) +0.045 / +0.185 s (expected ~0.05 / 0.19);
  - wheel→imu +0.015 s (true 0.015).
- **28 Oct G2, belt, `--lidar pose --windows 100:124 131:141 156:161 179:183.5`:** per-window +0.192 / +0.183 / +0.176 / +0.194 s,
  against +0.195 / +0.185 / +0.175 / +0.195 with `estimate_lidar_offset.py` then.
- **ptp4l 4.0 (from the .deb) parses `erdem-lidar-ptp4l.conf`.** Trailing comments are not allowed in ptp4l configs; they are on their own lines.
- **`age_probe.py`** against a stamped publisher in the isolated sim domain: an injected 50 ms age reads 50.7 ms; a 3 MB cloud costs nothing.
- **Belt interaction, synthetic** (belt start, four x-step transients, coupling K s with 0.1 s lag, camera 60 fps, noise
  2 mm/s): K 0 → NONE (3 seeds); K 0.01 / 0.02 → INTERACTION, lag +0.10 s, gain 10-11 / 20-22 mm/s per m/s²; K 0.005
  (2.6 mm/s p-p) → UNCLEAR. Not run on a real OAK-D series yet.
- **Not tested:** the 2D scan matching on a real cloud while the robot drives. No bag has the raw cloud together with driven
  motion; the two candidates had the robot moved by hand. On the floor in the lab, Q (correlation ≥ 0.9, robust spread ≤ 0.02 s)
  says whether it worked.
