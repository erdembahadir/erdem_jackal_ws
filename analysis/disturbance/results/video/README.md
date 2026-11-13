# Box impact video (supplementary material draft)

`box_impact_box25_adrc_r2_vs_box25_pid_r2.mp4` (1920x860, H.264, 30 fps, 977 frames, 8 MB) and `..._still.png` (frame 0.13 s after the hit). Made by `analysis/disturbance/box_video.py`
from the recorded OAK-D videos and bags of 13 Nov 2026 (originals untouched, no camera access).

- Runs: ADRC `box25_adrc_r2` (left) and tuned PID `box25_pid_r2` (right), first box under the wheels in each run, normal mode at the event, 1.0 km/h, box 300x120x25 mm lengthwise from the LEFT.
- Content: 2 s title card; part 1 real time, -5 .. +8 s around the hit; 1.5 s card; part 2 0.25x slow motion (every recorded frame of the 120 fps video shown at 30 fps), -1 .. +3 s.
  Under each view: lateral y of the lidar pose (blue, mm, relative to the quiet period before the box was laid) and w_cmd from `/treadmill/cmd_vel_raw` (orange, rad/s), cursor = current time.
- **Sync point t = 0 = the front-wheel hit**: the first sample where the high-passed IMU z acceleration exceeds 3 m/s^2 after the IMU event. The IMU event used in the other box analyses
  (`drops.imu_events`, first strong sample, ADRC 55.75 s, PID 45.65 s from the bag start) is the box being laid on the belt by hand (visible in the video, labelled in the clip); the hit follows
  2.27 s (ADRC, hit at 58.02 s) and 3.57 s (PID, 49.22 s) later. Alignment of the two clips about +-50 ms (IMU stamp up to 30 ms early, threshold crossing, 120 fps frame grid; camera = PC clock,
  robot = PC - 2 ms).
- Nothing in the clip is a measurement of the controllers beyond the two plotted signals; the box was placed by hand, so the box position along the belt differs between the two drops.
