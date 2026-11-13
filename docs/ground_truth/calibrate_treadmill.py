#!/usr/bin/env python3
"""Camera extrinsic calibration against the fixed treadmill frame (OFFLINE GROUND TRUTH ONLY, PC, no ROS, no network).

A reference tag (tag36h11 ID 2, 100 mm) is fixed on the treadmill CONSOLE face (tilted, facing the rear; the console may vibrate a little with
the belt running). With the camera FIXED and the belt STOPPED, the tool records the camera for 10 s (record_oakd pipeline, same exposure
options), averages the reference-tag pose over the recording, reports its noise and writes T_cam_treadmill.json:

    ~/venvs/depthai/bin/python docs/ground_truth/calibrate_treadmill.py --exposure 6000 --iso 1000 [--seconds 10]
    ~/venvs/depthai/bin/python docs/ground_truth/calibrate_treadmill.py --from ~/erdem_jackal_data/ground_truth/calib_<ts>_oakd   # re-process

Treadmill frame: x along the belt towards the hood, y lateral (left), z up (ROS convention). The frame comes from the reference tag plus a FIXED
rotation and offset that you measure:
  --face-tilt DEG   angle of the console face above vertical, leaning back (0 = vertical face looking to the rear, 90 = flat looking up);
                    default 0 when --tag-up is not given. Measure with an inclinometer / phone level on the console face.
  --tag-spin DEG    rotation of the tag about its own normal (0 = top edge up the face, + = counter-clockwise seen from the front)
  --tag-normal X Y Z / --tag-top X Y Z   explicit tag normal and top-edge direction in the treadmill frame (override tilt / spin)
  --tag-up hood|rear|left|right   old flat-tag mode (tag flat, top edge in that direction); used only if --face-tilt is not given
  --offset X Y Z    position of the tag centre in the treadmill frame [m] (x from the origin towards the hood, y left, z up); origin = tag - offset
The robot static check (static_cal.py, sheet step 3c) verifies the x direction and scale afterwards. Output ~/erdem_jackal_data/ground_truth/T_cam_treadmill.json (the file record_oakd.py looks for)
and a timestamped copy T_cam_treadmill_<ts>.json. Contents: timestamp, device, T_cam_treadmill (treadmill -> camera, 4 x 4), R, t, the ID 1
pose in the camera frame (the camera-moved reference), noise (position std per camera axis [mm], angle std [deg]), settings.
Re-run it whenever the camera has been touched.
"""
import argparse
import csv
import datetime
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tagpose as tp  # noqa: E402


def detect_ref(video_dir, ref_id, size, workers=None):
    """Per-frame (R, t) of the reference tag: lists of rotation matrices and translation vectors; found fraction; extra: ID 0 poses."""
    import multiprocessing as mp
    import robot_tag as rt
    cv2 = tp.load_cv2()
    cal = json.load(open(os.path.join(video_dir, 'intrinsics.json')))
    offs = rt.frame_offsets(os.path.join(video_dir, 'video.mjpeg'))
    n = len(offs) - 1
    ctx = mp.get_context('spawn')
    res = []
    with open(os.path.join(video_dir, 'video.mjpeg'), 'rb') as f:
        raw = f.read()
    tasks = [(k, 0.0, raw[offs[k]:offs[k + 1]]) for k in range(n)]
    with ctx.Pool(workers or max(1, (os.cpu_count() or 2) // 2), initializer=tp.worker_init,
                  initargs=(cal['K'], cal['dist'], size, [ref_id, 0], None)) as pool:
        res = pool.map(tp.worker_task, tasks, chunksize=16)
    return n, res, cal


def calibrate(res, ref_id, R_tm_tag, offset=(0.0, 0.0, 0.0), robot_up='hood', meta=None):
    R1 = [np.array(r[2][ref_id][0]).reshape(3, 3) for r in res if ref_id in r[2]]
    t1 = [np.array(r[2][ref_id][1]) for r in res if ref_id in r[2]]
    if len(R1) < 20:
        raise SystemExit(f'reference tag ID {ref_id} found in only {len(R1)} frames: move the camera / check the tag and the exposure')
    Rm = tp.mean_rotation(np.array(R1)); tm = np.mean(t1, axis=0)
    pos_sd = 1e3 * np.std(t1, axis=0)
    ang_sd = float(np.sqrt(np.mean([tp.angle_between(Rm, R) ** 2 for R in R1])))
    R_cam_tm = Rm @ np.asarray(R_tm_tag).T
    t_cam_tm = tm - R_cam_tm @ np.array(offset)
    T = np.eye(4); T[:3, :3] = R_cam_tm; T[:3, 3] = t_cam_tm
    return {'R_cam_treadmill': R_cam_tm.tolist(), 't_cam_treadmill_m': t_cam_tm.tolist(), 'T_cam_treadmill': T.tolist(),
            'ref_tag_id': ref_id, 'ref_tag_cam': {'R': Rm.tolist(), 't_m': tm.tolist()}, 'R_tm_ref_tag': np.asarray(R_tm_tag).tolist(),
            'mounting': meta or {}, 'robot_tag_up': robot_up,
            'offset_m': list(offset),
            'noise': {'pos_std_mm_cam_xyz': pos_sd.tolist(), 'angle_std_deg': ang_sd, 'frames_with_tag': len(R1)},
            'frame': 'treadmill: x along the belt towards the hood, y lateral (left), z up; p_cam = R p_tm + t (treadmill -> camera)'}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--from', dest='src', help='process an existing recording folder instead of recording')
    ap.add_argument('--seconds', type=float, default=10.0)
    ap.add_argument('--exposure', type=int, default=0); ap.add_argument('--iso', type=int, default=100)
    ap.add_argument('--fps', type=float, default=120.0)
    ap.add_argument('--ref-id', type=int, default=2); ap.add_argument('--belt-id', type=int, default=3); ap.add_argument('--tag-size', type=float, default=0.100)
    ap.add_argument('--tag-up', choices=list(tp.UP_DIR), default=None, help='flat reference tag: direction of its top edge (old mode)')
    ap.add_argument('--face-tilt', type=float, default=None, help='console face above vertical, leaning back [deg] (0 = vertical, 90 = flat up)')
    ap.add_argument('--tag-spin', type=float, default=0.0, help='tag rotated about its normal [deg]')
    ap.add_argument('--tag-normal', type=float, nargs=3, default=None); ap.add_argument('--tag-top', type=float, nargs=3, default=None)
    ap.add_argument('--robot-tag-up', choices=list(tp.UP_DIR), default='hood',
                    help='nominal mounting of the robot tag (its top edge towards the hood when the robot faces the hood): zero angles')
    ap.add_argument('--offset', type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=('X', 'Y', 'Z'),
                    help='position of the reference tag centre in the treadmill frame [m]')
    ap.add_argument('--out', default=tp.CALIB_DEFAULT)
    ap.add_argument('--out-dir', default=os.path.expanduser('~/erdem_jackal_data/ground_truth'))
    a = ap.parse_args(argv)
    ts = time.strftime('%Y%m%d_%H%M%S')
    src = a.src and os.path.expanduser(a.src)
    if not src:
        import depthai as dai
        import record_oakd as ro
        src = os.path.join(a.out_dir, f'calib_{ts}_oakd')
        S = ro.record(src, a.fps, a.seconds, dai.CameraBoardSocket.LEFT, 95, quiet=True, exposure=a.exposure, iso=a.iso)
        print(f'recorded {S["frames"]} frames, {S["achieved_fps"]} fps, dropped {S["dropped_frames"]} -> {src}')
    n, res, cal = detect_ref(src, a.ref_id, a.tag_size)
    if a.tag_normal is not None:
        Rtag, meta = tp.R_tm_tag_face(normal=a.tag_normal, top=a.tag_top or (0, 0, 1), spin_deg=a.tag_spin), {'normal': a.tag_normal, 'top': a.tag_top}
    elif a.face_tilt is not None or a.tag_up is None:
        ft = 0.0 if a.face_tilt is None else a.face_tilt
        Rtag, meta = tp.R_tm_tag_face(ft, a.tag_spin), {'face_tilt_deg': ft, 'tag_spin_deg': a.tag_spin}
        if a.face_tilt is None:
            print('NOTE: --face-tilt not given: assuming a VERTICAL console face (0 deg). Measure the tilt and pass --face-tilt.')
    else:
        Rtag, meta = tp.R_tm_tag_nominal(a.tag_up), {'tag_up': a.tag_up}
    d = calibrate(res, a.ref_id, Rtag, tuple(a.offset), a.robot_tag_up, meta)
    d['belt_tag_id'] = a.belt_id
    d.update({'timestamp': time.time(), 'timestamp_iso': datetime.datetime.now().isoformat(timespec='seconds'), 'device': cal.get('device'),
              'tag_size_m': a.tag_size, 'source_recording': src, 'frames': n, 'K': cal['K']})
    ns = d['noise']
    print(f'reference tag ID {a.ref_id}: found in {ns["frames_with_tag"]} of {n} frames ({100 * ns["frames_with_tag"] / n:.1f} %)')
    t = d['ref_tag_cam']['t_m']
    print(f'  pose in the camera frame: x {1e3 * t[0]:+.1f} y {1e3 * t[1]:+.1f} z {1e3 * t[2]:.1f} mm (distance {1e3 * np.linalg.norm(t):.0f} mm)')
    print(f'  noise over {len(res) / 120:.0f} s (calibrate with the belt STOPPED): position std {ns["pos_std_mm_cam_xyz"][0]:.2f} / {ns["pos_std_mm_cam_xyz"][1]:.2f} / '
          f'{ns["pos_std_mm_cam_xyz"][2]:.2f} mm (camera x / y / z = depth), orientation std {ns["angle_std_deg"]:.3f} deg; '
          f'mean of {ns["frames_with_tag"]} frames: error of the mean ~ std / sqrt(N)')
    if max(ns['pos_std_mm_cam_xyz']) > 1.0 or ns['angle_std_deg'] > 0.1:
        print('  WARNING: noisy reference (position std > 1 mm or angle std > 0.1 deg): move the camera closer, raise the light, lock the exposure')
    cal_obj = tp.Calib(d)
    zs = [r[2][0][1] for r in res if 0 in r[2]]
    if zs:
        R0 = [np.array(r[2][0][0]).reshape(3, 3) for r in res if 0 in r[2]]
        p, e = cal_obj.pose(tp.mean_rotation(np.array(R0)), np.mean(zs, axis=0))
        print(f'  robot tag ID 0 in the treadmill frame (check): x {p[0]:+.0f} y {p[1]:+.0f} z {p[2]:+.0f} mm, roll {e[0]:+.1f} pitch {e[1]:+.1f} yaw {e[2]:+.1f} deg')
    else:
        print('  robot tag ID 0 not seen in this recording (place the camera so that it sees both tags)')
    os.makedirs(os.path.dirname(os.path.expanduser(a.out)), exist_ok=True)
    stamped = os.path.join(os.path.dirname(os.path.expanduser(a.out)), f'T_cam_treadmill_{ts}.json')
    for p_ in (os.path.expanduser(a.out), stamped):
        json.dump(d, open(p_, 'w'), indent=1)
    print(f'saved {a.out} (and {stamped})')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
