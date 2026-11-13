# Belt ground truth from a fixed camera (offline only)

**Never an input to the estimator, controller or supervisor.** The video is analysed after the run, on the PC. The static
guard `erdem_treadmill_estimator/test/test_no_belt_inputs.py` forbids `belt_video`, `apriltag` and `ground_truth` in the
estimator and controller packages. `erdem_treadmill_tools/test/test_belt_video.py` checks that the tool has no ROS
publisher, subscriber or node.

## Tags

`apriltag_tag36h11_0-3_100mm.pdf`: tag36h11 IDs 0-3, one per A4 page, 100 mm black square, 100 mm scale bar. The pages
are made by `make_apriltag_sheet.py`, which uses OpenCV's tag36h11 dictionary, the same one the tool detects.

1. **Print.** Use "actual size" / 100 % (never "fit to page"), on matte paper.
2. **Check.** The scale bar and each black square must measure 100 mm (± 1 mm). Reprint if not.
3. **Cut.** Keep the 12.5 mm white margin around each black square.
4. **Tape.** Fix each tag flat to the belt at all four edges, IDs 0-3 spread around the loop.
5. **Measure.** Note the belt loop length (tape measure, along the belt) and the tag positions.
6. **Camera.** Fixed, on a tripod, looking at the top of the belt, with the whole tag visible over at least ~0.5 m of
   travel. Fixed focus and exposure if possible, and a short exposure: at 1.5 km/h a tag moves 14 mm in 1/30 s.

Rendered back at 100 dpi, the PDF's tags are detected with the right IDs and a 99.6 mm side (pixel quantisation).

## Tool

    ros2 run erdem_treadmill_tools belt_video VIDEO --loop-length L [--bag BAG | --estimate-csv CSV] [--out DIR]

It writes:
- `tag_speed.csv`: belt speed from the tag motion, per frame, plus bag time if aligned;
- `laps.csv`: per tag, the lap time, loop_length / lap time, and the speed integrated over the lap (a loop-length check).

How it works:
- **Metric speed:** each tag's displacement between frames, measured with that detection's own homography (a 100 mm square
  on the belt plane). It is local because one tag's homography extrapolated over the field of view gave a ~20 % scale
  error in testing.
- **Belt start:** the first time the speed reaches 0.05 m/s, the protocol's threshold.
- **Alignment:** the video's belt start is matched to the bag's `/treadmill/estimate` belt-speed crossing of 0.05 m/s. The
  offset therefore includes the estimate's own lag at the belt start, which is part of what the ground truth measures.

On a synthetic video (`belt_video_synth.py`: perspective camera, blur, noise, 0.2 m/s² ramp to 1.0 km/h):
- steady speed +0.3 %;
- belt start 24 ms late;
- lap speed exact (< 0.01 %);
- loop length within 0.5 %;
- alignment offset within 0.15 s of the known offset plus the estimate lag.

## Treadmill frame (13 Nov 2026)

Tags: ID 0 robot (side), ID 3 fixed reference on the treadmill side rail facing the camera (`--ref-id`, default 3). ID 2 unused; no belt tag.

1. `record_oakd.py --preview`: live window (the GUI runs in the main thread; from a worker thread OpenCV's Qt backend opens no window), nothing recorded;
   the robot tag and the reference tag always listed (ID, pose, distance, detection rate; "not visible" when absent).
2. `calibrate_treadmill.py`: 10 s with a live window, camera fixed, belt stopped; averages the reference pose, prints its noise, writes
   `T_cam_treadmill.json` (x towards the hood, y left, z up). The mounting is required: `--tag-normal X Y Z --tag-top X Y Z` (outward normal and top-edge
   direction in the treadmill frame), or `--face-tilt DEG` (rear-facing face leaning back) or `--tag-up DIR` (tag flat); `--tag-spin DEG`, `--offset X Y Z`
   (tag centre in the treadmill frame). The static robot check verifies the result.
3. `record_oakd.py` (json present): also writes `tag_pose_treadmill.csv` (robot tag and reference in the treadmill frame; reference jitter; `cam_moved`),
   beside an unchanged `frames.csv`. The rail may vibrate with the belt running, so the camera-moved flag needs a SUSTAINED shift of the 1 s mean
   (> 2 mm or 0.2 deg, two evaluations in a row); the jitter is logged and in `summary.json`, never a warning. Poses come from 6 worker processes.
4. `analysis/lab_20261113/static_cal.py`: robot at known x positions; checks the treadmill-frame x direction (angle of the motion from the frame x),
   scale and offset.

Tag size: a 100 mm tag at 2.6 m is ~30 px; on 13 Nov its pose noise was 32 mm in depth and 2.9 deg (10 s). Closer camera or `--tag-size 0.2`.
Angles are relative to the nominal mounting (tag flat, top edge towards the hood = 0; robot tag: top edge towards the robot's front).
