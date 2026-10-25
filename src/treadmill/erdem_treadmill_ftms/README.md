# erdem_treadmill_ftms

**Read-only** logger of the lab treadmill (Voit Pro Z10, Bluetooth name `FS-B34A05`) over the Fitness Machine Service (FTMS). Runs on
the PC. It publishes `/treadmill/state` (`erdem_treadmill_msgs/TreadmillState`, the same message as the simulator) as **evaluation ground
truth only**: the estimator and the controller never subscribe to it (static and runtime guard tests). This version never writes to the
treadmill (no Fitness Machine Control Point, no write at all; a unit test checks the package for writes).

## Setup (once, PC)
bleak lives in a venv inside the workspace (no system installs; `python3-venv` is not installed, so the venv has no own pip and uses the
system pip through `--system-site-packages`):

    cd ~/erdem_jackal_ws && python3 -m venv --without-pip --system-site-packages .venv_ftms && .venv_ftms/bin/python -m pip install bleak
    colcon build --packages-select erdem_treadmill_msgs erdem_treadmill_ftms

## Run
    $(ros2 pkg prefix erdem_treadmill_ftms)/lib/erdem_treadmill_ftms/ftms_logger.sh --no-ros                     # CSV only
    $(ros2 pkg prefix erdem_treadmill_ftms)/lib/erdem_treadmill_ftms/ftms_logger.sh --zenoh tcp/<robot-ip>:7447    # also /treadmill/state on the robot's zenoh graph
    $(ros2 pkg prefix erdem_treadmill_ftms)/lib/erdem_treadmill_ftms/ftms_logger.sh --sim                          # simulator graph (domain 42)

It scans for the name, connects, reads Supported Speed Range (0x2AD4) and Supported Inclination Range (0x2AD5), subscribes to Treadmill
Data (0x2ACD), writes `~/erdem_jackal_data/ftms/ftms_<time>.csv` (wall and monotonic time, raw hex, every parsed field), prints the
notification rate every 10 s and reconnects (2 .. 30 s backoff) when the link drops. Ctrl-C stops it.

Parser (`ftms_parser.py`): all treadmill data flags of FTMS v1.0 (speed present when bit 0 is CLEAR, average speed, total distance uint24,
inclination + ramp angle, elevation gain, pace, average pace, energy, heart rate, MET, elapsed / remaining time, force + power; reserved bits
are reported). Seen on the treadmill: flags `0x058C`. "Not available" values (0x7FFF, 0xFFFF, ...) become empty. `speed_target` in
`/treadmill/state` equals the measured speed (FTMS does not report the console's target).

## Belt acceleration (calibrates the sim ramp, `speed.ramp` 0.5 m/s^2 in treadmill.yaml)
Record with the belt running and nothing on it while the operator changes the speed on the console a few times (e.g. 2 -> 5 -> 8 -> 3 km/h,
waiting for each speed), then:

    ros2 run erdem_treadmill_ftms belt_accel ~/erdem_jackal_data/ftms/ftms_<time>.csv

Each ramp is fitted between 10 and 90 % of the change; ramps with fewer than 3 samples inside are flagged as coarse (lower bound). Median
acceleration and deceleration in m/s^2.

Tests: `colcon test --packages-select erdem_treadmill_ftms` (synthetic payloads built from the spec, ranges, no-write check, ramp fit).
