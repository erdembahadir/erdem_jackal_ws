"""Offline belt-speed ground truth from a fixed-camera video of AprilTags (tag36h11) taped to the belt.

OFFLINE ONLY: reads a video file (and optionally a recorded bag) and writes CSV files. It never publishes, never runs on
the robot during a run, and must never be an input to the estimator, controller or supervisor
(erdem_treadmill_estimator/test/test_no_belt_inputs.py forbids belt_video / AprilTag / ground_truth in those packages;
test/test_belt_video.py checks that this module has no ROS publisher or subscriber).

Method
- Tags: docs/ground_truth/apriltag_tag36h11_0-3_100mm.pdf (100 mm black square), detected with OpenCV
  (cv2.aruco.DICT_APRILTAG_36h11).
- Metric speed: per tag ID and pair of consecutive detections (gap <= max_gap frames), the displacement of the tag centre
  measured with the LOCAL homography of the newer detection (its four corners are a tag_size square on the belt plane),
  projected on that tag's direction of motion (principal direction of its displacements, positive = the way it moves).
  Local, because one tag's homography extrapolated over the whole field of view is not accurate enough for a metric
  (tested: ~20 % scale error 0.8 m away from the tag); near the tag it is. Per frame the median over the visible tags,
  then a centred moving average.
- Plane frame for the lap line: the homography of the largest detection (only the order along the belt matters there).
- Lap speed: each ID crosses a reference line (default: the middle of the observed range along the belt) once per lap;
  lap speed = loop_length / lap time. Without loop_length the integrated tag speed over each lap is reported instead (an
  estimate of the loop length, a consistency check).
- Belt start: the first time the smoothed tag speed reaches vb_detect (0.05 m/s, the protocol's timer threshold).
- Bag alignment: with record_oakd.py's frames.csv (--timestamps) the frames carry host wall-clock times, the bag's time base
  on this PC; the belt-start event (video vs /treadmill/estimate belt_speed >= vb_detect) is reported as the cross-check.
  Without timestamps the belt-start event gives the offset.
- Metric: with the factory intrinsics (--intrinsics, record_oakd.py) the corners are undistorted and each tag's pose comes
  from solvePnP with its known size (metric in the camera frame); without, the local homography below.

    belt_video VIDEO [--tag-size 0.1] [--loop-length L] [--bag BAG | --estimate-csv CSV] [--out DIR]
"""
import argparse
import csv
import json
import os

import cv2
import numpy as np

VB_DETECT = 0.05          # [m/s] sk_protocol_constants / protocol_steps: belt start detected at this belt speed
TAG_SIZE = 0.100          # [m] black square of docs/ground_truth/apriltag_tag36h11_0-3_100mm.pdf


def _dictionary():
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


def _detector_params():
    p = cv2.aruco.DetectorParameters_create()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return p


def read_timestamps(path):
    """t_wall_s per recorded frame (docs/ground_truth/record_oakd.py frames.csv; dropped frames are simply absent)."""
    with open(path) as f:
        return [float(r['t_wall_s']) for r in csv.DictReader(f)]


def read_intrinsics(path):
    """(K 3x3, dist) of the factory calibration (record_oakd.py intrinsics.json)."""
    j = json.load(open(path))
    return np.array(j['K'], float), np.array(j.get('dist', [0.0] * 5), float)


def detect_video(path, max_frames=None, timestamps=None, intrinsics=None):
    """Detections per frame: list of (t [s], {id: corners 4x2 px}). Time from the timestamps file (host wall clock, one
    row per frame of the video) or index / fps. With intrinsics (K, dist) the corners are undistorted (pixel coordinates
    of the ideal pinhole K)."""
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        raise IOError(f'cannot open video {path}')
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    ts = read_timestamps(timestamps) if timestamps else None
    d, prm = _dictionary(), _detector_params()
    out, k = [], 0
    while True:
        ok, frame = cap.read()
        if not ok or (max_frames is not None and k >= max_frames):
            break
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=prm)
        det = {}
        if ids is not None:
            for c, i in zip(corners, ids.ravel()):
                c = c.reshape(4, 2).astype(float)
                if intrinsics is not None:
                    K, D = intrinsics
                    c = cv2.undistortPoints(c.reshape(-1, 1, 2), K, D, P=K).reshape(4, 2)
                det[int(i)] = c
        if ts is not None and k >= len(ts):
            break
        out.append((ts[k] if ts is not None else k / fps, det))
        k += 1
    cap.release()
    return out, fps


def plane_homography(dets, tag_size=TAG_SIZE):
    """Image -> belt plane [m] from the largest detection (corner order of OpenCV: TL, TR, BR, BL of the tag)."""
    best, area = None, 0.0
    for _, det in dets:
        for c in det.values():
            a = cv2.contourArea(c.astype(np.float32))
            if a > area:
                best, area = c, a
    if best is None:
        raise ValueError('no tag detected in the video')
    sq = np.array([[0, 0], [tag_size, 0], [tag_size, tag_size], [0, tag_size]], float)
    H, _ = cv2.findHomography(best, sq)
    return H


def to_plane(H, pts):
    p = cv2.perspectiveTransform(np.asarray(pts, float).reshape(-1, 1, 2), H)
    return p.reshape(-1, 2)


def tag_tracks(dets, H):
    """{id: (t array, plane centre array n x 2 in the global plane frame, image corners n x 4 x 2)}"""
    tr = {}
    for t, det in dets:
        for i, c in det.items():
            tr.setdefault(i, ([], [], []))
            tr[i][0].append(t)
            tr[i][1].append(to_plane(H, c.mean(axis=0, keepdims=True))[0])
            tr[i][2].append(c)
    return {i: (np.array(a), np.array(b), np.array(cc)) for i, (a, b, cc) in tr.items()}


def tag_pose_centre(c, K, tag_size):
    """Tag centre in the camera frame [m] from its 4 corners (solvePnP IPPE_SQUARE, the tag's own size)."""
    h = tag_size / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)
    ok, _, tvec = cv2.solvePnP(obj, c.reshape(4, 1, 2), K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return tvec.ravel() if ok else None


def local_displacements(tr, max_dt, tag_size=TAG_SIZE, K=None):
    """Per consecutive pair of detections of one tag: (t, displacement [m], dt). With intrinsics K: the tag centres in the
    camera frame (solvePnP, metric from the tag size); without: in the newer detection's tag-plane frame (homography)."""
    t, _, C = tr
    sq = np.array([[0, 0], [tag_size, 0], [tag_size, tag_size], [0, tag_size]], float)
    out = []
    for k in range(1, len(t)):
        dt = t[k] - t[k - 1]
        if 0 < dt <= max_dt and K is not None:
            a, b = tag_pose_centre(C[k - 1], K, tag_size), tag_pose_centre(C[k], K, tag_size)
            if a is not None and b is not None:
                out.append((t[k], b - a, dt))
            continue
        if 0 < dt <= max_dt:
            Hk, _ = cv2.findHomography(C[k], sq)
            a = to_plane(Hk, C[k - 1].mean(axis=0, keepdims=True))[0]
            b = to_plane(Hk, C[k].mean(axis=0, keepdims=True))[0]
            out.append((t[k], b - a, dt))
    return out


def belt_direction(tracks, dt_max):
    """Unit vector along the belt, positive in the direction the tags move."""
    D = []
    for t, p, _ in tracks.values():
        for k in range(1, len(t)):
            if t[k] - t[k - 1] <= dt_max:
                D.append(p[k] - p[k - 1])
    D = np.array(D)
    if len(D) == 0:
        raise ValueError('no consecutive detections: cannot find the belt direction')
    big = D[np.linalg.norm(D, axis=1) > 1e-6]
    if len(big) == 0:
        return np.array([1.0, 0.0])                      # belt never moved: direction irrelevant
    _, _, vt = np.linalg.svd(big - 0 * big.mean(axis=0), full_matrices=False)
    u = vt[0]
    if np.sum(big @ u) < 0:
        u = -u
    return u


def tag_speed(dets, tracks, u, fps, max_gap=3, smooth_s=0.5, tag_size=TAG_SIZE, K=None):
    """Per frame: median along-belt speed of the visible tags [m/s] (NaN where none), smoothed (centred moving average).
    u (global direction) is not used for the metric; each tag's own direction of motion is (see the module doc)."""
    t_frames = np.array([t for t, _ in dets])
    v = np.full(len(t_frames), np.nan)
    per = [[] for _ in t_frames]
    idx = {t: k for k, t in enumerate(t_frames)}
    for tr in tracks.values():
        L = local_displacements(tr, max_gap / fps + 1e-9, tag_size, K)
        if not L:
            continue
        D = np.array([d for _, d, _ in L])
        big = D[np.linalg.norm(D, axis=1) > 1e-5]
        if len(big):
            _, _, vt = np.linalg.svd(big, full_matrices=False)
            ui = vt[0] if np.sum(big @ vt[0]) >= 0 else -vt[0]
        else:
            ui = np.array([1.0, 0.0])
        for tk, d, dt in L:
            per[idx[tk]].append(float(d @ ui) / dt)
    for k, x in enumerate(per):
        if x:
            v[k] = np.median(x)
    # fill short gaps, then smooth
    good = ~np.isnan(v)
    if good.sum() >= 2:
        v = np.interp(t_frames, t_frames[good], v[good])
    n = max(1, int(round(smooth_s * fps)))
    vs = np.convolve(v, np.ones(n) / n, mode='same')
    half = n // 2
    vs[:half] = v[:half]
    vs[len(v) - half:] = v[len(v) - half:]
    return t_frames, v, vs


def belt_start(t, v, threshold=VB_DETECT):
    """First time v reaches threshold after having been below it (None if it never does)."""
    below = np.where(v < threshold)[0]
    if len(below) == 0:
        return None
    k = np.where((v >= threshold) & (np.arange(len(v)) > below[0]))[0]
    if len(k) == 0:
        return None
    k = k[0]
    if k == 0:
        return float(t[0])
    f = (threshold - v[k - 1]) / (v[k] - v[k - 1])        # interpolate the crossing
    return float(t[k - 1] + f * (t[k] - t[k - 1]))


def laps(tracks, u, t_frames, v, loop_length=None, s_ref=None):
    """Lap times per tag ID from the crossings of the reference line s = s_ref (along the belt).
    Rows: (id, t_start, t_end, lap_s, speed_m_s (loop_length / lap; NaN without loop_length), integrated_length_m)."""
    if s_ref is None:
        s_all = np.concatenate([p @ u for _, p, _ in tracks.values()])
        s_ref = 0.5 * (s_all.min() + s_all.max())
    rows = []
    for i, (t, p, _) in tracks.items():
        s = p @ u
        cr = []
        for k in range(1, len(t)):
            if s[k - 1] < s_ref <= s[k] and t[k] - t[k - 1] < 0.5:
                f = (s_ref - s[k - 1]) / (s[k] - s[k - 1])
                cr.append(t[k - 1] + f * (t[k] - t[k - 1]))
        for a, b in zip(cr[:-1], cr[1:]):
            k = (t_frames >= a) & (t_frames <= b)
            L_int = float(np.trapz(v[k], t_frames[k])) if k.sum() > 1 else np.nan
            sp = loop_length / (b - a) if loop_length else np.nan
            rows.append((i, a, b, b - a, sp, L_int))
    return sorted(rows, key=lambda r: r[1]), s_ref


def read_estimate_bag(bag):
    """(t, belt_speed) of /treadmill/estimate from a recorded bag (header stamps) - offline read, no subscription."""
    import rosbag2_py  # noqa: PLC0415 (optional dependency, only for --bag)
    from rclpy.serialization import deserialize_message  # noqa: PLC0415
    from rosidl_runtime_py.utilities import get_message  # noqa: PLC0415
    r = rosbag2_py.SequentialReader()
    storage = 'mcap' if any(f.endswith('.mcap') for f in os.listdir(bag)) else 'sqlite3'
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=storage), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {x.name: x.type for x in r.get_all_topics_and_types()}
    name = '/treadmill/estimate'
    if name not in types:
        raise ValueError(f'{bag} has no {name}')
    T, V = [], []
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == name:
            m = deserialize_message(data, get_message(types[topic]))
            T.append(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec)
            V.append(m.belt_speed)
    return np.array(T), np.array(V)


def read_estimate_csv(path):
    """(t, belt_speed) from a CSV with columns t and belt_speed (e.g. bag2csv output)."""
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return np.array([float(r['t']) for r in rows]), np.array([float(r['belt_speed']) for r in rows])


def align(t_video, v_video, t_bag, v_bag, threshold=VB_DETECT):
    """Offset t_bag - t_video from the belt-start events of both (the estimate lags the belt a little: the EKF's
    response time; that lag is part of what the ground truth measures, so no correction is applied)."""
    a = belt_start(t_video, v_video, threshold)
    b = belt_start(t_bag, v_bag, threshold)
    if a is None or b is None:
        raise ValueError('belt start not found in the video or the bag')
    return b - a, a, b


def analyse(video, tag_size=TAG_SIZE, loop_length=None, max_gap=3, smooth_s=0.5, timestamps=None, intrinsics=None):
    """intrinsics: path of intrinsics.json (factory calibration) or (K, dist); timestamps: frames.csv of record_oakd.py."""
    if isinstance(intrinsics, str):
        intrinsics = read_intrinsics(intrinsics)
    dets, fps = detect_video(video, timestamps=timestamps, intrinsics=intrinsics)
    H = plane_homography(dets, tag_size)
    tracks = tag_tracks(dets, H)
    u = belt_direction(tracks, max_gap / fps + 1e-9)
    t, v_raw, v = tag_speed(dets, tracks, u, fps, max_gap, smooth_s, tag_size, None if intrinsics is None else intrinsics[0])
    lp, s_ref = laps(tracks, u, t, v, loop_length)
    return dict(fps=fps, H=H, u=u, t=t, v_raw=v_raw, v=v, laps=lp, s_ref=s_ref, t_start=belt_start(t, v),
                n_frames=len(dets), n_detections=sum(len(d) for _, d in dets))


def main(argv=None):
    ap = argparse.ArgumentParser(description='Offline belt speed from a fixed-camera AprilTag video (ground truth only).')
    ap.add_argument('video')
    ap.add_argument('--tag-size', type=float, default=TAG_SIZE, help='black square [m] (default 0.100)')
    ap.add_argument('--loop-length', type=float, default=None, help='belt loop length [m] for the lap-time speed')
    ap.add_argument('--bag', default=None, help='recorded robot bag: align on the belt start of /treadmill/estimate')
    ap.add_argument('--estimate-csv', default=None, help='alternative to --bag: CSV with t, belt_speed')
    ap.add_argument('--out', default=None, help='output folder (default: next to the video)')
    ap.add_argument('--intrinsics', default=None, help='intrinsics.json of record_oakd.py (factory calibration): PnP metric')
    ap.add_argument('--timestamps', default=None, help='frames.csv of record_oakd.py: host wall-clock time per frame')
    a = ap.parse_args(argv)
    R = analyse(a.video, a.tag_size, a.loop_length, timestamps=a.timestamps, intrinsics=a.intrinsics)
    out = a.out or os.path.splitext(a.video)[0] + '_belt_video'
    os.makedirs(out, exist_ok=True)
    offset = None
    if a.bag or a.estimate_csv:
        tb, vb = read_estimate_bag(a.bag) if a.bag else read_estimate_csv(a.estimate_csv)
        ev, tv0, tb0 = align(R['t'], R['v'], tb, vb)
        if a.timestamps:
            # host timestamps: the video is already on the bag's clock (same PC clock if the bag was recorded on this PC;
            # otherwise PC - robot clock offset, chrony / NTP). The belt-start event is the cross-check: it differs from 0 by
            # the estimate's lag at the belt start (+ any clock offset).
            offset = 0.0
            print(f'aligned by host timestamps; cross-check by the belt start: video {tv0:.3f}, bag {tb0:.3f} -> '
                  f'difference {ev:.3f} s (estimate lag + clock offset)')
        else:
            offset = ev
            print(f'belt start: video {tv0:.3f} s, bag {tb0:.3f} s -> t_bag = t_video + {offset:.3f} s')
    with open(os.path.join(out, 'tag_speed.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_video_s', 't_bag_s', 'speed_raw_m_s', 'speed_m_s'])
        for t, vr, v in zip(R['t'], R['v_raw'], R['v']):
            w.writerow([f'{t:.4f}', '' if offset is None else f'{t + offset:.4f}', f'{vr:.5f}', f'{v:.5f}'])
    with open(os.path.join(out, 'laps.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['tag_id', 't_start_s', 't_end_s', 'lap_s', 'speed_m_s', 'integrated_length_m'])
        for r in R['laps']:
            w.writerow([r[0]] + [f'{x:.4f}' for x in r[1:]])
    print(f'{R["n_frames"]} frames, {R["n_detections"]} detections, {len(R["laps"])} laps; belt start (video) '
          f'{R["t_start"]}; output {out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
