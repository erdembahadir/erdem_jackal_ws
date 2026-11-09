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
                    this PC), t_device_s, exposure_us
  intrinsics.json   factory calibration of the camera at the recorded resolution (K, distortion, model), device id
  summary.json      requested / achieved fps, dropped frames (sequence gaps), duration
Stop with Ctrl-C (per protocol run: start before the belt start, stop after the console STOP).
The highest stable rate is found with --probe: 120, then 90, 60 fps for 10 s each, reporting the achieved rate and drops.
"""
import argparse
import csv
import datetime
import json
import os
import signal
import sys
import time

import depthai as dai


def build(fps, socket, quality):
    p = dai.Pipeline()
    cam = p.create(dai.node.MonoCamera)
    cam.setBoardSocket(socket)
    cam.setResolution(dai.MonoCameraProperties.SensorResolution.THE_800_P)
    cam.setFps(fps)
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


def record(out, fps, seconds, socket, quality, quiet=False):
    os.makedirs(out, exist_ok=True)
    stop = {'now': False}
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__('now', True))
    with dai.Device(build(fps, socket, quality), maxUsbSpeed=dai.UsbSpeed.SUPER) as dev:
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
        w.writerow(['seq', 't_host_mono_s', 't_wall_s', 't_device_s', 'exposure_us'])
        n, seq0, last, drops, t_first, t_last = 0, None, None, 0, None, None
        t_end = time.monotonic() + seconds if seconds else None
        while not stop['now'] and (t_end is None or time.monotonic() < t_end):
            pkt = q.get()
            f_video.write(pkt.getData().tobytes())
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
                        hasattr(pkt, 'getExposureTime') else ''])
            n += 1
        f_video.close(); f_csv.close()
    dur = (t_last - t_first) if n > 1 else 0.0
    S = {'requested_fps': fps, 'frames': n, 'duration_s': round(dur, 3), 'achieved_fps': round((n - 1) / dur, 2) if dur > 0 else 0,
         'dropped_frames': drops, 'usb': usb, 'wall_offset_s': off0, 'wall_offset_end_s': wall_offset(),
         'started': datetime.datetime.fromtimestamp(t_first + off0).isoformat() if t_first else None}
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
    record(os.path.join(a.out, f'{a.run}_oakd'), a.fps, a.seconds, sock, a.quality)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
