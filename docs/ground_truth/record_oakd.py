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
the CAMERA frame (x right, y down in the image, z = depth along the optical axis; the robot/treadmill mapping depends on the mount
and is not fixed, so it is not applied: robot_tag.py derives the robot axis from the motion, offline). The angles are those of the tag
relative to a tag that faces the camera upright (all 0 then): roll about camera x, pitch about y, yaw about z, R = Rz Ry Rx. The
text updates at --pose-hz (default 5) so it is readable; outline and axes follow every displayed frame. --tag-id marks the robot tag.

--exposure US --iso N: manual exposure and gain, locked for the whole recording (default: auto). Auto gain reacts to people
entering the view and can wash out the tag (proto_pid_10_r2, 11 Nov). The exposure must fit in one frame period
(8333 us at 120 fps); ISO 100-1600.
"""
import argparse
import csv
import datetime
import json
import os
import queue
import signal
import sys
import threading
import time

import depthai as dai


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
    try:
        import cv2
    except ImportError:
        sys.path.append('/usr/lib/python3/dist-packages')      # system OpenCV; venv packages keep precedence
        import cv2
    return cv2


def tag_pose(cv2, np, corners, K, D, obj):
    """(ok, rvec, tvec, (x, y, z) [mm], (roll, pitch, yaw) [deg]) of a detected tag in the camera frame (x right, y down, z depth).
    R_rel = R diag(1, -1, -1): a tag facing the camera upright (marker z toward the camera, y up) gives 0, 0, 0."""
    c = corners.astype(np.float32)
    ok, rv, tv = cv2.solvePnP(obj, c, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return False, None, None, None, None
    # IPPE alone gave roll / pitch several degrees off for a near face-on tag with this lens's 8-term distortion (synthetic test);
    # a few Levenberg-Marquardt iterations on the reprojection error remove it
    rv, tv = cv2.solvePnPRefineLM(obj, c, K, D, rv, tv)
    R = cv2.Rodrigues(rv)[0] @ np.diag([1.0, -1.0, -1.0])
    roll = np.degrees(np.arctan2(R[2, 1], R[2, 2]))
    pitch = np.degrees(-np.arcsin(np.clip(R[2, 0], -1, 1)))
    yaw = np.degrees(np.arctan2(R[1, 0], R[0, 0]))
    return True, rv, tv, tuple(1e3 * tv.ravel()), (roll, pitch, yaw)


class Display:
    """Live view in its own thread. offer() never blocks the recorder: a full slot means this display frame is skipped."""

    def __init__(self, label, K, D, tag_size, stats, stop, every, tag_id=0, pose_hz=5.0):
        import numpy as np
        self.np, self.cv2 = np, load_cv2()
        self.label, self.K, self.D, self.stats, self.stop = label, np.array(K), np.array(D), stats, stop
        h = tag_size / 2
        self.obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
        self.tag_size, self.every = tag_size, every
        self.tag_id, self.pose_period = tag_id, 1.0 / max(pose_hz, 0.1)
        self.q = queue.Queue(maxsize=1)
        self.skipped = 0
        self.closed = threading.Event()
        self.th = threading.Thread(target=self.run, daemon=True)
        self.th.start()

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
        win = f'REC {self.label} - OAK-D recording (closing this window does not stop the recording; Ctrl-C does)'
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(win, 960, 600)
        tw = []
        last_txt, seen = {}, {}
        while not self.stop['now']:
            try:
                data = self.q.get(timeout=0.2)
            except queue.Empty:
                cv2.waitKey(1)
                continue
            img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)
            if img is None:
                continue
            tw.append(time.monotonic()); tw = tw[-60:]
            corners, ids, _ = detect(img)
            vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
            n = 0 if ids is None else len(ids)
            now = time.monotonic()
            if n:
                cv2.aruco.drawDetectedMarkers(vis, corners, ids)
                for c, i in zip(corners, ids.ravel()):
                    c = c.reshape(4, 2)
                    edge = np.mean(np.linalg.norm(np.roll(c, -1, 0) - c, axis=1))
                    ok, rv, tv, pos, rpy = tag_pose(cv2, np, c, self.K, self.D, self.obj)
                    txt = f'ID {i}  {edge:.0f} px' + (f'  {np.linalg.norm(tv):.2f} m' if ok else '')
                    x, y = c.min(0).astype(int)
                    cv2.putText(vis, txt, (x, max(110, y - 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 5)
                    cv2.putText(vis, txt, (x, max(110, y - 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
                    if ok:
                        cv2.drawFrameAxes(vis, self.K, self.D, rv, tv, self.tag_size * 1.0, 3)
                        if int(i) not in last_txt or now - last_txt[int(i)][0] >= self.pose_period:   # text at the lower rate
                            last_txt[int(i)] = (now, pos, rpy)
                        seen[int(i)] = now
            rows = sorted((i for i in seen if now - seen[i] < 0.5),
                          key=lambda i: (i != self.tag_id, i))
            if rows:
                h0 = vis.shape[0] - 28 - 56 * min(len(rows), 4)
                ov = vis.copy()
                cv2.rectangle(ov, (0, h0 - 34), (700, vis.shape[0]), (0, 0, 0), -1)
                vis = cv2.addWeighted(ov, 0.6, vis, 0.4, 0)
                cv2.putText(vis, 'tag pose, CAMERA frame: x right, y down, z depth (optical axis); angles about x / y / z',
                            (8, h0 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
                for r_, i in enumerate(rows[:4]):
                    _, pos, rpy = last_txt[i]
                    col = (0, 255, 255) if i == self.tag_id else (0, 255, 0)
                    y0 = h0 + 22 + 56 * r_
                    cv2.putText(vis, f'ID {i}{" (robot)" if i == self.tag_id else ""}   x {pos[0]:+8.1f}   y {pos[1]:+8.1f}   z {pos[2]:8.1f} mm',
                                (8, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.75, col, 2)
                    cv2.putText(vis, f'      roll {rpy[0]:+7.2f}   pitch {rpy[1]:+7.2f}   yaw {rpy[2]:+7.2f} deg',
                                (8, y0 + 26), cv2.FONT_HERSHEY_SIMPLEX, 0.75, col, 2)
            st = self.stats
            dfps = (len(tw) - 1) / (tw[-1] - tw[0]) if len(tw) > 5 else 0.0
            l1 = f'{self.label}   recorded {st["fps"]:5.1f} fps   dropped {st["drops"]}   frames {st["n"]}'
            l2 = f'display {dfps:4.1f} fps (every {self.every}th frame, skipped {self.skipped})   tags {n}   tag {1e3 * self.tag_size:.0f} mm'
            cv2.rectangle(vis, (0, 0), (vis.shape[1], 80), (0, 0, 0), -1)
            cv2.circle(vis, (25, 28), 12, (0, 0, 255), -1)
            cv2.putText(vis, 'REC', (45, 39), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3)
            cv2.putText(vis, l1, (130, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2)
            cv2.putText(vis, l2, (130, 68), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (220, 220, 220), 2)
            cv2.imshow(win, vis)
            cv2.waitKey(1)
            if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                print('display window closed; the recording continues (Ctrl-C stops it)', flush=True)
                break
        self.closed.set()
        try:
            cv2.destroyAllWindows(); cv2.waitKey(1)
        except Exception:
            pass

    def finish(self):
        self.th.join(timeout=2.0)


def record(out, fps, seconds, socket, quality, quiet=False, show=False, label='', show_fps=30.0, tag_size=0.100,
           exposure=0, iso=100, tag_id=0, pose_hz=5.0):
    if exposure > 0 and (exposure > 1e6 / fps or not 100 <= iso <= 1600):
        raise ValueError(f'manual exposure {exposure} us must be <= {1e6 / fps:.0f} us at {fps:.0f} fps, ISO 100-1600 (got {iso})')
    os.makedirs(out, exist_ok=True)
    stop = {'now': False}
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__('now', True))
    with dai.Device(build(fps, socket, quality, exposure, iso), maxUsbSpeed=dai.UsbSpeed.SUPER) as dev:
        usb = str(dev.getUsbSpeed())
        cal = dev.readCalibration()
        K = cal.getCameraIntrinsics(socket, 1280, 800)
        D = cal.getDistortionCoefficients(socket)
        json.dump({'device': dev.getMxId(), 'socket': str(socket), 'width': 1280, 'height': 800, 'K': K, 'dist': D,
                   'model': str(cal.getDistortionModel(socket)), 'usb': usb,
                   'note': 'factory calibration (DepthAI readCalibration), OpenCV convention'},
                  open(os.path.join(out, 'intrinsics.json'), 'w'), indent=1)
        q = dev.getOutputQueue('mjpeg', maxSize=60, blocking=True)
        off0 = wall_offset()
        f_video = open(os.path.join(out, 'video.mjpeg'), 'wb')
        f_csv = open(os.path.join(out, 'frames.csv'), 'w', newline='')
        w = csv.writer(f_csv)
        w.writerow(['seq', 't_host_mono_s', 't_wall_s', 't_device_s', 'exposure_us', 'iso'])
        n, seq0, last, drops, t_first, t_last = 0, None, None, 0, None, None
        stats = {'n': 0, 'drops': 0, 'fps': 0.0}
        disp, every, tdq = None, max(1, int(round(fps / show_fps))), []
        if show:
            disp = Display(label or os.path.basename(out), K, D, tag_size, stats, stop, every, tag_id, pose_hz)
        t_end = time.monotonic() + seconds if seconds else None
        while not stop['now'] and (t_end is None or time.monotonic() < t_end):
            pkt = q.get()
            data = pkt.getData().tobytes()
            f_video.write(data)
            if disp is not None and n % every == 0 and not disp.closed.is_set():
                disp.offer(data)
            seq = pkt.getSequenceNum()
            th = pkt.getTimestamp().total_seconds()
            td = pkt.getTimestampDevice().total_seconds()
            if last is not None and seq > last + 1:
                drops += seq - last - 1
            last = seq
            if seq0 is None:
                seq0, t_first = seq, th
            t_last = th
            w.writerow([seq, f'{th:.6f}', f'{th + off0:.6f}', f'{td:.6f}', pkt.getExposureTime().total_seconds() * 1e6 if
                        hasattr(pkt, 'getExposureTime') else '', pkt.getSensitivity() if hasattr(pkt, 'getSensitivity') else ''])
            n += 1
            if disp is not None:
                tdq.append(td); tdq = tdq[-120:]
                stats.update(n=n, drops=drops, fps=(len(tdq) - 1) / (tdq[-1] - tdq[0]) if len(tdq) > 10 else 0.0)
        f_video.close(); f_csv.close()
        stop['now'] = True                                   # ends the display thread too
        if disp is not None:
            disp.finish()
    dur = (t_last - t_first) if n > 1 else 0.0
    S = {'requested_fps': fps, 'frames': n, 'duration_s': round(dur, 3), 'achieved_fps': round((n - 1) / dur, 2) if dur > 0 else 0,
         'dropped_frames': drops, 'usb': usb, 'wall_offset_s': off0, 'wall_offset_end_s': wall_offset(),
         'started': datetime.datetime.fromtimestamp(t_first + off0).isoformat() if t_first else None,
         'exposure': f'manual {int(exposure)} us ISO {int(iso)}' if exposure > 0 else 'auto',
         'show': bool(show), 'display_every_n': every if show else None, 'display_frames_skipped': disp.skipped if disp else None}
    json.dump(S, open(os.path.join(out, 'summary.json'), 'w'), indent=1)
    if not quiet:
        print(json.dumps(S))
    return S


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default=os.path.expanduser('~/erdem_jackal_data/ground_truth'))
    ap.add_argument('--run', default=time.strftime('%Y%m%d_%H%M%S'))
    ap.add_argument('--fps', type=float, default=120.0)
    ap.add_argument('--seconds', type=float, default=0.0, help='0 = until Ctrl-C')
    ap.add_argument('--camera', choices=['left', 'right'], default='left')
    ap.add_argument('--quality', type=int, default=95)
    ap.add_argument('--probe', action='store_true', help='find the highest stable rate (120 / 90 / 60 fps, 10 s each)')
    ap.add_argument('--show', action='store_true', help='live window while recording (display frames may be skipped, recorded ones never)')
    ap.add_argument('--show-fps', type=float, default=30.0, help='approximate on-screen rate with --show (every Nth frame)')
    ap.add_argument('--tag-size', type=float, default=0.100, help='tag edge [m] for the distance shown with --show')
    ap.add_argument('--tag-id', type=int, default=0, help='robot tag ID: its pose is listed first (yellow) with --show')
    ap.add_argument('--pose-hz', type=float, default=5.0, help='update rate of the pose text with --show (outline / axes follow every displayed frame)')
    ap.add_argument('--exposure', type=int, default=0, help='manual exposure [us], locked (<= frame period); 0 = auto')
    ap.add_argument('--iso', type=int, default=100, help='manual ISO 100-1600 with --exposure')
    a = ap.parse_args(argv)
    if not dai.Device.getAllAvailableDevices():
        sys.exit('no OAK device found (USB3 cable / port, power; udev rule for vendor 03e7)')
    sock = dai.CameraBoardSocket.LEFT if a.camera == 'left' else dai.CameraBoardSocket.RIGHT
    if a.probe:
        for f in (120.0, 90.0, 60.0):
            S = record(os.path.join(a.out, f'probe_{a.run}_{int(f)}fps'), f, 10.0, sock, a.quality, quiet=True)
            ok = S['dropped_frames'] == 0 and S['achieved_fps'] >= 0.98 * f
            print(f'{f:.0f} fps: achieved {S["achieved_fps"]}, dropped {S["dropped_frames"]}, USB {S["usb"]} -> {"stable" if ok else "not stable"}')
            if ok:
                print(f'highest stable rate: {f:.0f} fps')
                return 0
        return 1
    try:
        record(os.path.join(a.out, f'{a.run}_oakd'), a.fps, a.seconds, sock, a.quality, show=a.show, label=a.run,
               show_fps=a.show_fps, tag_size=a.tag_size, exposure=a.exposure, iso=a.iso, tag_id=a.tag_id, pose_hz=a.pose_hz)
    except ValueError as e:
        sys.exit(str(e))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
