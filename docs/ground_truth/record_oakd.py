#!/usr/bin/env python3
"""Record the belt ground-truth video with the Luxonis OAK-D (original, P/N A00110-INTL): one mono OV9282 (global shutter,
1280 x 800), up to 120 fps, on THIS PC over USB3.

OFFLINE GROUND TRUTH ONLY. Pure DepthAI over USB: no ROS, no network, never published anywhere. Never an input to the
estimator, controller or supervisor (guard: erdem_treadmill_estimator/test/test_no_belt_inputs.py forbids depthai / oakd /
belt_video / apriltag / ground_truth in those packages; erdem_treadmill_tools/test/test_belt_video.py checks this script
has no ROS import).

Runs in the DepthAI venv (no system pip):  ~/venvs/depthai/bin/python docs/ground_truth/record_oakd.py --out DIR [--fps 120]
Writes to DIR/<run>_oakd/:
  video.mjpeg       MJPEG stream from the on-device encoder (quality --quality, default 95)
  frames.csv        seq, t_host_mono_s (DepthAI host-synced timestamp), t_wall_s (host wall clock = ROS / bag time base on
                    this PC), t_device_s, exposure_us, iso (sensor sensitivity of the frame)
  intrinsics.json   factory calibration of the camera at the recorded resolution (K, distortion, model), device id
  summary.json      requested / achieved fps, dropped frames (sequence gaps), duration
Stop with Ctrl-C (per protocol run: start before the belt start, stop after the console STOP).
The highest stable rate is found with --probe: 120, then 90, 60 fps for 10 s each, reporting the achieved rate and drops.

--show: a live window while recording (tag36h11 outlines and IDs, recorded fps, dropped frames; title "REC <run>", red REC
marker). Recording has priority: every Nth recorded MJPEG packet (about --show-fps on screen) is handed to a display thread
through a one-slot queue without waiting; if the display is behind, that display frame is skipped, never a recorded one.
No extra USB traffic (the display decodes the packets already recorded). Closing the window does not stop the recording;
Ctrl-C stops both. OpenCV comes from the system Python if the venv has none (same Python / numpy).
--show also overlays the live tag pose (display only, in the display thread; the recorded stream and files are unchanged): per detected
tag the outline, the axes (x red, y green, z blue) and a text panel with x, y, z [mm] and roll, pitch, yaw [deg] of the tag centre in
the CAMERA frame (x right, y down in the image, z = depth along the optical axis) or, when the treadmill calibration exists (below), the
TREADMILL frame (x towards the hood, y left, z up). The angles are those of the tag relative to its nominal mounting (camera frame: facing
the camera upright; treadmill frame: flat, top edge towards the hood): R = Rz Ry Rx. Each listed tag also shows its detection rate over
the last ~2 s. The text updates at --pose-hz (default 5) so it is readable; outline and axes follow every displayed frame. --tag-id marks
the robot tag (default 0), --ref-id the fixed reference tag (default: the calibration's, else 3); both are always listed ("not visible" when absent).
--preview: the same live window WITHOUT recording (no files), to place the camera: all detected tags with ID, pose, distance and detection
rate. Closing the window or Ctrl-C ends it.

Treadmill frame (calibrate_treadmill.py writes ~/erdem_jackal_data/ground_truth/T_cam_treadmill.json from the fixed reference tag (default ID 3) on the
treadmill side rail, facing the camera): if that json exists (--calib to point elsewhere, --no-treadmill-pose to ignore it), recording also writes
  tag_pose_treadmill.csv  seq, t_wall_s, then found, x/y/z [mm], roll/pitch/yaw [deg] in the treadmill frame for the robot tag (ID 0), the same with
                          a ref_ prefix for the reference tag (--ref-id, default 3), ref_jitter_mm /
                          ref_jitter_deg (rms scatter of the reference about its 1 s mean: vibration with the belt running; logged, never a warning)
                          and cam_moved (1 only after a SUSTAINED shift of the 1 s mean of the reference tag above 2 mm or 0.2 deg for 2 consecutive
                          evaluations, i.e. the camera was moved), beside an UNCHANGED frames.csv.
The poses are computed by --pose-workers separate processes fed through a non-blocking queue (a frame that finds the queue full is skipped
in this CSV only, never in the recording; the count is in summary.json together with the reference-tag jitter and shift statistics), so the
recording stays at 120 fps with 0 dropped frames.

--exposure US --iso N: manual exposure and gain, locked for the whole recording (default: auto). Auto gain reacts to people
entering the view and can wash out the tag (proto_pid_10_r2, 11 Nov). The exposure must fit in one frame period
(8333 us at 120 fps); ISO 100-1600.
"""
import argparse
import collections
import csv
import datetime
import json
import multiprocessing as mp
import os
import queue
import signal
import sys
import threading
import time

import depthai as dai

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tagpose as tp  # noqa: E402

def build(fps, socket, quality, exposure=0, iso=100):
    p = dai.Pipeline()
    cam = p.create(dai.node.MonoCamera)
    cam.setBoardSocket(socket)
    cam.setResolution(dai.MonoCameraProperties.SensorResolution.THE_800_P)
    cam.setFps(fps)
    if exposure > 0:
        cam.initialControl.setManualExposure(int(exposure), int(iso))
    enc = p.create(dai.node.VideoEncoder)
    enc.setDefaultProfilePreset(fps, dai.VideoEncoderProperties.Profile.MJPEG)
    enc.setQuality(quality)
    cam.out.link(enc.input)
    xo = p.create(dai.node.XLinkOut)
    xo.setStreamName('mjpeg')
    enc.bitstream.link(xo.input)
    return p


def wall_offset():
    """Host wall clock - host monotonic clock (DepthAI timestamps are on the host steady clock)."""
    a = time.time(); m = time.monotonic(); b = time.time()
    return 0.5 * (a + b) - m


def load_cv2():
    return tp.load_cv2()


def tag_pose(cv2, np, corners, K, D, obj):
    """(ok, rvec, tvec, (x, y, z) [mm], (roll, pitch, yaw) [deg]) of a detected tag in the camera frame (x right, y down, z depth), angles
    relative to a tag facing the camera upright (R_rel = R diag(1, -1, -1))."""
    ok, rv, tv = tp.solve(cv2, corners, K, D, obj)
    if not ok:
        return False, None, None, None, None
    R = cv2.Rodrigues(rv)[0] @ tp.FACE
    return True, rv, tv, tuple(1e3 * tv.ravel()), tp.euler_zyx(R)


class Display:
    """Live view. run() MUST be called from the MAIN thread (OpenCV's Qt backend opens no window and prints "QObject::killTimer: Timers cannot be
    stopped from another thread" otherwise); the capture loop runs in a worker thread and calls offer(), which never blocks the recorder: a full
    slot means this display frame is skipped."""

    def __init__(self, label, K, D, tag_size, stats, stop, every, tag_id=0, pose_hz=5.0, calib=None, ref_id=2, preview=False):
        import numpy as np
        self.np, self.cv2 = np, load_cv2()
        self.label, self.K, self.D, self.stats, self.stop = label, np.array(K), np.array(D), stats, stop
        self.obj = tp.obj_points(tag_size)
        self.tag_size, self.every = tag_size, every
        self.tag_id, self.ref_id, self.calib, self.preview = tag_id, ref_id, calib, preview
        self.pose_period = 1.0 / max(pose_hz, 0.1)
        self.q = queue.Queue(maxsize=1)
        self.skipped = 0
        self.closed = threading.Event()

    def offer(self, data):
        try:
            self.q.put_nowait(data)
        except queue.Full:
            self.skipped += 1

    def run(self):
        cv2, np = self.cv2, self.np
        d36 = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        if hasattr(cv2.aruco, 'ArucoDetector'):
            detect = cv2.aruco.ArucoDetector(d36, cv2.aruco.DetectorParameters()).detectMarkers
        else:                                                    # OpenCV 4.6
            prm = cv2.aruco.DetectorParameters_create()
            detect = lambda img: cv2.aruco.detectMarkers(img, d36, parameters=prm)  # noqa: E731
        kind = 'PREVIEW (not recording)' if self.preview else 'REC'
        win = (f'{kind} {self.label} - OAK-D (press q in this window or Ctrl-C to stop; closing the window does not stop the recording)' if not self.preview
               else f'PREVIEW {self.label} - OAK-D, nothing is recorded (press q, close the window or Ctrl-C to end)')
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(win, 960, 600)
        tw = []
        last_txt, seen = {}, {}
        hist = collections.deque(maxlen=60)                      # ids detected in the last displayed frames (detection rate)
        refq = collections.deque(maxlen=30)
        moved, jit, bad_since = None, None, None
        frame_name = 'TREADMILL frame: x hood, y left, z up' if self.calib else 'CAMERA frame: x right, y down, z depth'
        while not self.stop['now']:
            try:
                data = self.q.get(timeout=0.2)
            except queue.Empty:
                if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
                    print('q pressed: stopping', flush=True)
                    self.stop['now'] = True
                    break
                continue
            img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)
            if img is None:
                continue
            now = time.monotonic()
            tw.append(now); tw = tw[-60:]
            corners, ids, _ = detect(img)
            vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
            n = 0 if ids is None else len(ids)
            hist.append(set() if ids is None else {int(i) for i in ids.ravel()})
            if n:
                cv2.aruco.drawDetectedMarkers(vis, corners, ids)
                for c, i in zip(corners, ids.ravel()):
                    i = int(i)
                    c = c.reshape(4, 2)
                    edge = np.mean(np.linalg.norm(np.roll(c, -1, 0) - c, axis=1))
                    ok, rv, tv = tp.solve(cv2, c, self.K, self.D, self.obj)
                    txt = f'ID {i}  {edge:.0f} px' + (f'  {np.linalg.norm(tv):.2f} m' if ok else '')
                    x, y = c.min(0).astype(int)
                    cv2.putText(vis, txt, (x, max(110, y - 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 5)
                    cv2.putText(vis, txt, (x, max(110, y - 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
                    if not ok:
                        continue
                    cv2.drawFrameAxes(vis, self.K, self.D, rv, tv, self.tag_size * 1.0, 3)
                    seen[i] = now
                    R = cv2.Rodrigues(rv)[0]
                    if self.calib is not None:
                        pos, rpy = self.calib.pose(R, tv)
                    else:
                        pos, rpy = tuple(1e3 * tv.ravel()), tp.euler_zyx(R @ tp.FACE)
                    if i not in last_txt or now - last_txt[i][0] >= self.pose_period:    # text at the lower rate
                        last_txt[i] = (now, pos, rpy)
                    if self.calib is not None and i == self.ref_id:
                        refq.append((R, tv.ravel()))
                        if len(refq) >= 20:
                            st_ = tp.shift_stats(np.array([q_[0] for q_ in refq]), np.array([q_[1] for q_ in refq]), self.calib)
                            moved = (st_['dm'], st_['da'], st_['lim_m'], st_['lim_a'])
                            jit = (st_['jm'], st_['ja'])
                            if st_['bad']:
                                bad_since = bad_since or now
                            else:
                                bad_since = None
            expected = [self.tag_id, self.ref_id]
            rows = expected + sorted(i for i in seen if now - seen[i] < 0.5 and i not in expected)[:3]
            if True:
                nr = len(rows)
                h0 = vis.shape[0] - 24 - 56 * nr - (30 if self.calib else 0)
                ov = vis.copy()
                cv2.rectangle(ov, (0, h0 - 34), (760, vis.shape[0]), (0, 0, 0), -1)
                vis = cv2.addWeighted(ov, 0.6, vis, 0.4, 0)
                cv2.putText(vis, f'tag pose, {frame_name}; angles about x / y / z vs the nominal mounting', (8, h0 - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
                for r_, i in enumerate(rows):
                    vis_now = i in seen and now - seen[i] < 0.5 and i in last_txt
                    rate = 100.0 * sum(i in h for h in hist) / max(len(hist), 1)
                    role = ' (robot)' if i == self.tag_id else ' (ref)' if i == self.ref_id else ''
                    col = (0, 255, 255) if i == self.tag_id else (255, 200, 0) if i == self.ref_id else (0, 255, 0)
                    y0 = h0 + 22 + 56 * r_
                    if not vis_now:
                        cv2.putText(vis, f'ID {i}{role}  not visible   det {rate:3.0f} %', (8, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (130, 130, 130), 2)
                        continue
                    _, pos, rpy = last_txt[i]
                    cv2.putText(vis, f'ID {i}{role}  x {pos[0]:+8.1f}  y {pos[1]:+8.1f}  z {pos[2]:8.1f} mm   det {rate:3.0f} %',
                                (8, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
                    cv2.putText(vis, f'      roll {rpy[0]:+7.2f}  pitch {rpy[1]:+7.2f}  yaw {rpy[2]:+7.2f} deg',
                                (8, y0 + 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
                if self.calib is not None:
                    if moved is None:
                        msg, col = f'calibration {self.calib.stamp}: reference ID {self.ref_id} not seen yet', (0, 165, 255)
                    elif bad_since is not None and now - bad_since >= 1.0:
                        msg, col = f'CAMERA MOVED? ID {self.ref_id} 1 s mean shifted {moved[0]:.1f} mm {moved[1]:.2f} deg for {now - bad_since:.0f} s (limit {moved[2]:.1f} mm / {moved[3]:.2f} deg)', (0, 0, 255)
                    else:
                        msg, col = (f'camera fixed: ID {self.ref_id} shift {moved[0]:.1f} mm {moved[1]:.2f} deg, jitter {jit[0]:.2f} mm {jit[1]:.2f} deg (calib {self.calib.stamp})',
                                    (0, 255, 0))
                    cv2.putText(vis, msg, (8, vis.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
            st = self.stats
            dfps = (len(tw) - 1) / (tw[-1] - tw[0]) if len(tw) > 5 else 0.0
            if self.preview:
                l1 = f'{self.label}   camera {st["fps"]:5.1f} fps   frames {st["n"]}'
            else:
                l1 = f'{self.label}   recorded {st["fps"]:5.1f} fps   dropped {st["drops"]}   frames {st["n"]}'
            l2 = f'display {dfps:4.1f} fps (every {self.every}th frame, skipped {self.skipped})   tags {n}   tag {1e3 * self.tag_size:.0f} mm'
            cv2.rectangle(vis, (0, 0), (vis.shape[1], 80), (0, 0, 0), -1)
            cv2.circle(vis, (25, 28), 12, (0, 0, 255) if not self.preview else (0, 200, 255), -1)
            cv2.putText(vis, 'REC' if not self.preview else 'PRV', (45, 39), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                        (0, 0, 255) if not self.preview else (0, 200, 255), 3)
            cv2.putText(vis, l1, (130, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2)
            cv2.putText(vis, l2, (130, 68), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (220, 220, 220), 2)
            cv2.imshow(win, vis)
            if cv2.waitKey(1) & 0xFF in (ord('q'), 27):          # q or Esc in the window: stop cleanly (recording: same as one Ctrl-C)
                print('q pressed: stopping', flush=True)
                self.stop['now'] = True
                break
            if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                print('display window closed' + ('' if self.preview else '; the recording continues (Ctrl-C stops it)'), flush=True)
                if self.preview:
                    self.stop['now'] = True
                break
        self.closed.set()
        try:
            cv2.destroyAllWindows(); cv2.waitKey(1)
        except Exception:
            pass

    def finish(self):
        pass


class PoseRecorder:
    """Per-frame tag poses in the treadmill frame, computed in worker PROCESSES. offer() never blocks the recorder (queue full = this frame
    is skipped in the pose CSV only). Writes tag_pose_treadmill.csv beside frames.csv, sorted by seq at the end.
    Tags: robot (ID 0) and the fixed reference (default ID 3). The reference tag is also monitored: over the last ~1 s its mean pose
    is compared with the calibration (a SUSTAINED shift above 2 mm / 0.2 deg for 2 consecutive evaluations = 'camera moved?'), and its
    jitter (rms scatter about the 1 s mean: vibration with the belt running) is logged but never a warning."""
    G = ['found', 'x_mm', 'y_mm', 'z_mm', 'roll_deg', 'pitch_deg', 'yaw_deg']
    COLS = (['seq', 't_wall_s'] + G + ['ref_' + c for c in G] + ['ref_jitter_mm', 'ref_jitter_deg', 'cam_moved'])

    def __init__(self, out, K, D, tag_size, calib, tag_id, ref_id, workers):
        self.path, self.calib, self.tag_id, self.ref_id = os.path.join(out, 'tag_pose_treadmill.csv'), calib, tag_id, ref_id
        ctx = mp.get_context('spawn')
        self.tq, self.rq = ctx.Queue(maxsize=96), ctx.Queue()
        self.workers = [ctx.Process(target=_pose_worker, args=(self.tq, self.rq, K, D, tag_size, [tag_id, ref_id], calib.d), daemon=True)
                        for _ in range(workers)]
        for w in self.workers:
            w.start()
        self.skipped = 0
        self.n_out = 0
        self.max_drift = (0.0, 0.0)
        self.jit = []                      # (pos mm, angle deg) per evaluation
        self.moved_flag = 0
        self.bad_evals = 0
        self.moved_events = 0
        self.jit_now = ('', '')
        self.th = threading.Thread(target=self._write, daemon=True)
        self.th.start()

    def offer(self, seq, tw, data):
        try:
            self.tq.put_nowait((seq, tw, data))
        except queue.Full:
            self.skipped += 1

    def _row_group(self, out, tid):
        o = out.get(tid)
        if o is None or o[2] is None:
            return [0] + [''] * 6
        (x, y, z), (ro, pi, ya) = o[2]
        return [1, f'{x:.2f}', f'{y:.2f}', f'{z:.2f}', f'{ro:.3f}', f'{pi:.3f}', f'{ya:.3f}']

    def _write(self):
        import numpy as np
        f = open(self.path, 'w', newline='')
        w = csv.writer(f); w.writerow(self.COLS)
        ref = collections.deque(maxlen=120)
        done = 0
        while done < len(self.workers):
            try:
                r = self.rq.get(timeout=1.0)
            except queue.Empty:
                if not any(w_.is_alive() for w_ in self.workers) and self.rq.empty():
                    break                                          # workers gone without sentinels: do not wait forever
                continue
            if r is None:
                done += 1
                continue
            seq, tw, out = r
            row = [seq, f'{tw:.6f}'] + self._row_group(out, self.tag_id) + self._row_group(out, self.ref_id)
            if self.ref_id in out:
                ref.append((out[self.ref_id][0].reshape(3, 3), out[self.ref_id][1]))
                if len(ref) >= 60 and seq % 60 == 0:             # evaluate about every 0.5 s on the last ~1 s
                    st_ = tp.shift_stats(np.array([a for a, _ in ref]), np.array([b for _, b in ref]), self.calib)
                    dm, da, jm, ja = st_['dm'], st_['da'], st_['jm'], st_['ja']
                    self.jit_now = (f'{jm:.3f}', f'{ja:.3f}'); self.jit.append((jm, ja))
                    self.max_drift = (max(self.max_drift[0], dm), max(self.max_drift[1], da))
                    self.bad_evals = self.bad_evals + 1 if st_['bad'] else 0
                    flag = int(self.bad_evals >= 2)                # sustained: two evaluations (>= 0.5 s apart) in a row beyond the limits
                    if flag and not self.moved_flag:
                        self.moved_events += 1
                        print(f'WARNING camera moved? reference ID {self.ref_id}: 1 s mean shifted {dm:.1f} mm / {da:.2f} deg from the calibration '
                              f'(limit {st_["lim_m"]:.1f} mm / {st_["lim_a"]:.2f} deg = max(2 mm / 0.2 deg, 3 x standard error {st_["se_m"]:.1f} mm / '
                              f'{st_["se_a"]:.2f} deg); jitter {jm:.1f} mm / {ja:.2f} deg) at frame {seq}', flush=True)
                    elif not flag and self.moved_flag:
                        print(f'camera check: reference ID {self.ref_id} back within the limits ({dm:.1f} mm / {da:.2f} deg)', flush=True)
                    self.moved_flag = flag
            row += list(self.jit_now) if self.jit_now[0] != '' else ['', '']
            row.append(self.moved_flag)
            w.writerow(row)
            self.n_out += 1
        f.close()

    def finish(self):
        for _ in self.workers:
            try:
                self.tq.put(None, timeout=5)
            except queue.Full:
                pass
        self.th.join(timeout=60)
        for w in self.workers:
            w.join(timeout=5)
            if w.is_alive():
                w.terminate(); w.join(timeout=2)
        for q_ in (self.tq, self.rq):
            q_.cancel_join_thread(); q_.close()
        rows = list(csv.reader(open(self.path)))
        hdr, body = rows[0], rows[1:]
        body.sort(key=lambda r: int(r[0]))
        with open(self.path, 'w', newline='') as f:
            cw = csv.writer(f); cw.writerow(hdr); cw.writerows(body)
        import numpy as np
        j = np.array(self.jit) if self.jit else np.zeros((1, 2))
        return {'pose_rows': len(body), 'pose_frames_skipped': self.skipped, 'ref_max_shift_mm': round(self.max_drift[0], 3),
                'ref_max_shift_deg': round(self.max_drift[1], 3), 'ref_jitter_median_mm': round(float(np.median(j[:, 0])), 3),
                'ref_jitter_max_mm': round(float(j[:, 0].max()), 3), 'ref_jitter_median_deg': round(float(np.median(j[:, 1])), 3),
                'ref_jitter_max_deg': round(float(j[:, 1].max()), 3), 'camera_moved_events': self.moved_events,
                'treadmill_calibration': self.calib.stamp}


def _pose_worker(tq, rq, K, D, tag_size, ids, calib_dict):
    tp.worker_init(K, D, tag_size, ids, calib_dict)
    while True:
        t = tq.get()
        if t is None:
            rq.put(None)
            return
        rq.put(tp.worker_task(t))


def record(out, fps, seconds, socket, quality, quiet=False, show=False, label='', show_fps=30.0, tag_size=0.100,
           exposure=0, iso=100, tag_id=0, pose_hz=5.0, calib=None, ref_id=2, pose_workers=6):
    if exposure > 0 and (exposure > 1e6 / fps or not 100 <= iso <= 1600):
        raise ValueError(f'manual exposure {exposure} us must be <= {1e6 / fps:.0f} us at {fps:.0f} fps, ISO 100-1600 (got {iso})')
    os.makedirs(out, exist_ok=True)
    stop = {'now': False}
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__('now', True))      # one Ctrl-C (or kill) stops cleanly
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__('now', True))
    pr = None
    with dai.Device(build(fps, socket, quality, exposure, iso), maxUsbSpeed=dai.UsbSpeed.SUPER) as dev:
        usb = str(dev.getUsbSpeed())
        cal = dev.readCalibration()
        K = cal.getCameraIntrinsics(socket, 1280, 800)
        D = cal.getDistortionCoefficients(socket)
        json.dump({'device': dev.getMxId(), 'socket': str(socket), 'width': 1280, 'height': 800, 'K': K, 'dist': D,
                   'model': str(cal.getDistortionModel(socket)), 'usb': usb,
                   'note': 'factory calibration (DepthAI readCalibration), OpenCV convention'},
                  open(os.path.join(out, 'intrinsics.json'), 'w'), indent=1)
        if calib is not None:
            pr = PoseRecorder(out, K, D, tag_size, calib, tag_id, ref_id, pose_workers)
            print(f'treadmill-frame poses: calibration {calib.stamp}, {pose_workers} worker processes -> {pr.path}', flush=True)
        q = dev.getOutputQueue('mjpeg', maxSize=60, blocking=True)
        off0 = wall_offset()
        f_video = open(os.path.join(out, 'video.mjpeg'), 'wb')
        f_csv = open(os.path.join(out, 'frames.csv'), 'w', newline='')
        w = csv.writer(f_csv)
        w.writerow(['seq', 't_host_mono_s', 't_wall_s', 't_device_s', 'exposure_us', 'iso'])
        stats = {'n': 0, 'drops': 0, 'fps': 0.0}
        disp, every = None, max(1, int(round(fps / show_fps)))
        if show:
            disp = Display(label or os.path.basename(out), K, D, tag_size, stats, stop, every, tag_id, pose_hz, calib, ref_id)
        t_end = time.monotonic() + seconds if seconds else None
        st = {'n': 0, 'seq0': None, 'last': None, 'drops': 0, 't_first': None, 't_last': None, 'tdq': []}

        def capture():
            try:
                while not stop['now'] and (t_end is None or time.monotonic() < t_end):
                    pkt = q.get()
                    data = pkt.getData().tobytes()
                    f_video.write(data)
                    if disp is not None and st['n'] % every == 0 and not disp.closed.is_set():
                        disp.offer(data)
                    seq = pkt.getSequenceNum()
                    th = pkt.getTimestamp().total_seconds()
                    td = pkt.getTimestampDevice().total_seconds()
                    if st['last'] is not None and seq > st['last'] + 1:
                        st['drops'] += seq - st['last'] - 1
                    st['last'] = seq
                    if st['seq0'] is None:
                        st['seq0'], st['t_first'] = seq, th
                    st['t_last'] = th
                    if pr is not None:
                        pr.offer(seq, th + off0, data)
                    w.writerow([seq, f'{th:.6f}', f'{th + off0:.6f}', f'{td:.6f}', pkt.getExposureTime().total_seconds() * 1e6 if
                                hasattr(pkt, 'getExposureTime') else '', pkt.getSensitivity() if hasattr(pkt, 'getSensitivity') else ''])
                    st['n'] += 1
                    if disp is not None:
                        st['tdq'].append(td); st['tdq'] = st['tdq'][-120:]
                        tdq = st['tdq']
                        stats.update(n=st['n'], drops=st['drops'], fps=(len(tdq) - 1) / (tdq[-1] - tdq[0]) if len(tdq) > 10 else 0.0)
            finally:
                stop['now'] = True                           # ends the display loop in the main thread too

        try:
            if disp is not None:
                cap = threading.Thread(target=capture)
                cap.start()
                disp.run()                                   # GUI in the main thread; returns when stop is set (q, Ctrl-C, --seconds) or the window is closed
                cap.join()                                   # window closed: the recording continues until Ctrl-C / --seconds
            else:
                capture()
        finally:
            stop['now'] = True
            f_video.close(); f_csv.close()                   # always flushed and closed, whatever ended the recording
        n, drops, t_first, t_last = st['n'], st['drops'], st['t_first'], st['t_last']
    dur = (t_last - t_first) if n > 1 else 0.0
    S = {'requested_fps': fps, 'frames': n, 'duration_s': round(dur, 3), 'achieved_fps': round((n - 1) / dur, 2) if dur > 0 else 0,
         'dropped_frames': drops, 'usb': usb, 'wall_offset_s': off0, 'wall_offset_end_s': wall_offset(),
         'started': datetime.datetime.fromtimestamp(t_first + off0).isoformat() if t_first else None,
         'exposure': f'manual {int(exposure)} us ISO {int(iso)}' if exposure > 0 else 'auto',
         'show': bool(show), 'display_every_n': every if show else None, 'display_frames_skipped': disp.skipped if disp else None}
    if pr is not None:
        S.update(pr.finish())
    json.dump(S, open(os.path.join(out, 'summary.json'), 'w'), indent=1)
    if not quiet:
        print(json.dumps(S))
    return S


def preview(fps, socket, quality, exposure, iso, tag_size, tag_id, ref_id, pose_hz, calib, show_fps=30.0):
    """Live positioning window, nothing recorded."""
    stop = {'now': False}
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__('now', True))
    with dai.Device(build(fps, socket, quality, exposure, iso), maxUsbSpeed=dai.UsbSpeed.SUPER) as dev:
        cal = dev.readCalibration()
        K = cal.getCameraIntrinsics(socket, 1280, 800)
        D = cal.getDistortionCoefficients(socket)
        q = dev.getOutputQueue('mjpeg', maxSize=8, blocking=False)
        stats = {'n': 0, 'drops': 0, 'fps': 0.0}
        every = max(1, int(round(fps / show_fps)))
        disp = Display('positioning preview', K, D, tag_size, stats, stop, every, tag_id, pose_hz, calib, ref_id, preview=True)
        def capture():
            n, tdq = 0, []
            try:
                while not stop['now'] and not disp.closed.is_set():
                    pkt = q.tryGet()
                    if pkt is None:
                        time.sleep(0.002)
                        continue
                    if n % every == 0:
                        disp.offer(pkt.getData().tobytes())
                    tdq.append(pkt.getTimestampDevice().total_seconds()); tdq = tdq[-120:]
                    n += 1
                    stats.update(n=n, fps=(len(tdq) - 1) / (tdq[-1] - tdq[0]) if len(tdq) > 10 else 0.0)
            finally:
                stop['now'] = True

        cap = threading.Thread(target=capture)
        cap.start()
        disp.run()                                           # GUI in the main thread
        stop['now'] = True
        cap.join()


def check_run_dir(path, force=False):
    """None if the run folder is free (missing or empty) or has been moved aside (force); else the refusal text. Nothing is ever deleted."""
    if not os.path.isdir(path) or not os.listdir(path):
        return None
    if not force:
        return (f'refusing to overwrite the existing run folder {path} ({len(os.listdir(path))} files): choose another --run, or --force '
                f'to move it aside and record anew')
    aside = f'{path}.replaced_{time.strftime("%Y%m%d_%H%M%S")}'
    os.rename(path, aside)
    print(f'--force: existing run folder moved to {aside}')
    return None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default=os.path.expanduser('~/erdem_jackal_data/ground_truth'))
    ap.add_argument('--run', default=time.strftime('%Y%m%d_%H%M%S'))
    ap.add_argument('--fps', type=float, default=120.0)
    ap.add_argument('--seconds', type=float, default=0.0, help='0 = until Ctrl-C')
    ap.add_argument('--camera', choices=['left', 'right'], default='left')
    ap.add_argument('--jpeg-quality', '--quality', dest='quality', type=int, default=95,
                    help='on-device MJPEG quality 1-100 (default 95, unchanged); lower = smaller files (80: see the sheet)')
    ap.add_argument('--probe', action='store_true', help='find the highest stable rate (120 / 90 / 60 fps, 10 s each)')
    ap.add_argument('--show', action='store_true', help='live window while recording (display frames may be skipped, recorded ones never)')
    ap.add_argument('--preview', action='store_true', help='live positioning window, nothing recorded')
    ap.add_argument('--show-fps', type=float, default=30.0, help='approximate on-screen rate with --show (every Nth frame)')
    ap.add_argument('--tag-size', type=float, default=0.100, help='tag edge [m]')
    ap.add_argument('--tag-id', type=int, default=0, help='robot tag ID (listed first, yellow)')
    ap.add_argument('--ref-id', type=int, default=None, help='fixed reference tag ID (blue; default: the one in the calibration json, else 3)')
    ap.add_argument('--pose-hz', type=float, default=5.0, help='update rate of the pose text with --show / --preview')
    ap.add_argument('--calib', default=tp.CALIB_DEFAULT, help='T_cam_treadmill.json (calibrate_treadmill.py)')
    ap.add_argument('--no-treadmill-pose', action='store_true', help='ignore the calibration: no tag_pose_treadmill.csv, camera frame in the overlay')
    ap.add_argument('--pose-workers', type=int, default=6, help='processes for tag_pose_treadmill.csv')
    ap.add_argument('--exposure', type=int, default=0, help='manual exposure [us], locked (<= frame period); 0 = auto')
    ap.add_argument('--iso', type=int, default=100, help='manual ISO 100-1600 with --exposure')
    ap.add_argument('--force', action='store_true',
                    help='the run folder <out>/<run>_oakd exists and is not empty: move it aside to <run>_oakd.replaced_<time> and record anew (default: refuse)')
    a = ap.parse_args(argv)
    if not (a.probe or a.preview):
        msg = check_run_dir(os.path.join(a.out, f'{a.run}_oakd'), a.force)
        if msg:
            sys.exit(msg)
    if not dai.Device.getAllAvailableDevices():
        sys.exit('no OAK device found (USB3 cable / port, power; udev rule for vendor 03e7)')
    sock = dai.CameraBoardSocket.LEFT if a.camera == 'left' else dai.CameraBoardSocket.RIGHT
    calib = None if a.no_treadmill_pose else tp.Calib.load(a.calib)
    if a.ref_id is None:
        a.ref_id = calib.ref_id if calib is not None else 3
    if a.probe:
        for f in (120.0, 90.0, 60.0):
            S = record(os.path.join(a.out, f'probe_{a.run}_{int(f)}fps'), f, 10.0, sock, a.quality, quiet=True)
            ok = S['dropped_frames'] == 0 and S['achieved_fps'] >= 0.98 * f
            print(f'{f:.0f} fps: achieved {S["achieved_fps"]}, dropped {S["dropped_frames"]}, USB {S["usb"]} -> {"stable" if ok else "not stable"}')
            if ok:
                print(f'highest stable rate: {f:.0f} fps')
                return 0
        return 1
    if a.exposure > 0 and (a.exposure > 1e6 / a.fps or not 100 <= a.iso <= 1600):
        sys.exit(f'manual exposure {a.exposure} us must be <= {1e6 / a.fps:.0f} us at {a.fps:.0f} fps, ISO 100-1600 (got {a.iso})')
    if a.preview:
        preview(a.fps, sock, a.quality, a.exposure, a.iso, a.tag_size, a.tag_id, a.ref_id, a.pose_hz, calib, a.show_fps)
        return 0
    try:
        record(os.path.join(a.out, f'{a.run}_oakd'), a.fps, a.seconds, sock, a.quality, show=a.show, label=a.run,
               show_fps=a.show_fps, tag_size=a.tag_size, exposure=a.exposure, iso=a.iso, tag_id=a.tag_id, pose_hz=a.pose_hz,
               calib=calib, ref_id=a.ref_id, pose_workers=a.pose_workers)
    except ValueError as e:
        sys.exit(str(e))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
