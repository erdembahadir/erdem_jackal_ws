#!/usr/bin/env python3
"""Side-by-side MP4 of one box impact of two runs (OFFLINE, reads the recorded OAK-D video and the bags; nothing is written next to the originals, no camera access).

    python3 box_video.py [--a box25_adrc_r2 --impact-a 55.8] [--b box25_pid_r2 --impact-b 45.7] [--offset -0.002]

Sync point t = 0: the FRONT-WHEEL HIT. The IMU event used elsewhere (drops.imu_events, first strong sample) turned out to be the box being laid on the belt by hand (visible in the
video), 2-4 s before the box reaches the wheels; t = 0 here is the first sample after that event where the high-passed IMU z acceleration exceeds 3 m/s^2 (the box under the front wheels).

Layout (1920 x 860): the two camera views (1280x800 scaled to 960x600), under each a plot of the lateral y of the lidar pose (blue, mm, relative to the 5-1 s before the
impact) and w_cmd (`/treadmill/cmd_vel_raw`, orange, rad/s) from the bag, with a cursor. Title cards, then PART 1 real time (-3 .. +8 s around the impact, 30 fps from the 120 fps
recording), then PART 2 0.25x slow motion (-1 .. +3 s, every recorded frame at 30 fps). Both videos are synchronised on the IMU impact (drops.imu_events: first strong sample of the
high-passed z acceleration, robot clock); the camera time is the PC wall clock, robot = PC + offset. Sync uncertainty: the IMU message is stamped up to ~30 ms before it is
published and the onset detector takes the first strong sample (tens of ms), so the two clips are aligned to about +-50 ms, not better.
Encoded with OpenCV's bundled H.264 (avc1).
"""
import argparse
import csv
import glob
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'robot_bringup'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'docs', 'ground_truth'))
sys.path.append('/usr/lib/python3/dist-packages')
import cv2  # noqa: E402
import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import box_20261113 as bx  # noqa: E402
import drops  # noqa: E402
import robot_tag as rt  # noqa: E402

GT = os.path.expanduser('~/erdem_jackal_data/ground_truth')
W, H, VW, VH, PH = 1920, 860, 960, 600, 260
PRE, POST = 5.0, 8.0
SPRE, SPOST = 1.0, 3.0


class Clip:
    def __init__(self, label, impact_hint, off):
        self.label = label
        self.R = bx.load(label, off)
        ev = [e[0] for e in drops.imu_events(self.R['imu_t'], self.R['az'])]
        self.te = min(ev, key=lambda x: abs(x - impact_hint))            # s from the bag start, robot clock
        if abs(self.te - impact_hint) > 1.0:
            raise SystemExit(f'{label}: no IMU impact within 1 s of {impact_hint} (events {ev})')
        d = f'{GT}/{label}_oakd'
        rows = list(csv.DictReader(open(d + '/frames.csv')))
        self.tw = np.array([float(r['t_wall_s']) for r in rows])
        self.offs = rt.frame_offsets(d + '/video.mjpeg')
        self.f = open(d + '/video.mjpeg', 'rb')
        # impact on the camera (PC wall) clock: robot = PC + off  ->  PC = robot - off
        self.t_imp_pc = self.R['t0'] + self.te - off
        self.ctrl = label.split('_')[1].upper()
        R = self.R
        t, az = R['imu_t'], R['az']
        hp = az - np.convolve(np.pad(az, (33, 32), mode='edge'), np.ones(66) / 66, 'valid')
        k = np.where((t > self.te) & (t < self.te + 8) & (np.abs(hp) > 3.0))[0]
        if not len(k):
            raise SystemExit(f'{label}: no front-wheel hit (|hp az| > 3 m/s^2) within 8 s of the event at {self.te:.1f} s')
        self.te_laid = self.te
        self.te = float(t[k[0]])                                          # sync point (bag time) = the front-wheel hit
        self.th_rel = self.te - self.te_laid                              # s after the box was laid
        self.t_imp_pc = self.R['t0'] + self.te - off
        pre = (R['lid_t'] >= self.te_laid - 5) & (R['lid_t'] <= self.te_laid - 1)
        self.y_t = R['lid_t'] - self.te; self.y = R['lid'][:, 1] - np.median(R['lid'][pre, 1])
        self.w_t = R['cmd_t'] - self.te; self.w = R['cmd'][:, 1]

    def frame(self, tau):
        k = int(np.clip(np.searchsorted(self.tw, self.t_imp_pc + tau), 1, len(self.tw) - 1))
        if abs(self.tw[k - 1] - (self.t_imp_pc + tau)) < abs(self.tw[k] - (self.t_imp_pc + tau)):
            k -= 1
        self.f.seek(int(self.offs[k]))
        img = cv2.imdecode(np.frombuffer(self.f.read(int(self.offs[k + 1] - self.offs[k])), np.uint8), cv2.IMREAD_GRAYSCALE)
        return cv2.cvtColor(cv2.resize(img, (VW, VH), interpolation=cv2.INTER_AREA), cv2.COLOR_GRAY2BGR)


def plot_bg(clip, ylim, wlim, xr):
    fig = plt.figure(figsize=(VW / 100, PH / 100), dpi=100)
    ax = fig.add_axes([0.075, 0.2, 0.84, 0.72])
    ax.plot(clip.y_t, clip.y, color='#1f77b4', lw=1.6)
    ax.set_ylim(*ylim); ax.set_xlim(*xr); ax.set_ylabel('lateral y [mm]', color='#1f77b4', fontsize=9); ax.tick_params(labelsize=8)
    ax.axvline(0, color='r', lw=0.8, ls='--'); ax.axhline(0, color='0.7', lw=0.6); ax.set_xlabel('time from the front-wheel hit [s]', fontsize=9)
    a2 = ax.twinx(); a2.plot(clip.w_t, clip.w, color='#ff7f0e', lw=1.4); a2.set_ylim(*wlim); a2.tick_params(labelsize=8)
    a2.set_ylabel('w_cmd [rad/s]', color='#ff7f0e', fontsize=9)
    fig.canvas.draw()
    img = cv2.cvtColor(np.asarray(fig.canvas.buffer_rgba()), cv2.COLOR_RGBA2BGR)
    pos = ax.transData.transform([(xr[0], 0), (xr[1], 0)])
    x0, x1 = pos[0][0], pos[1][0]
    plt.close(fig)
    return img, x0, x1, ax.bbox.y0, ax.bbox.y1


def put(img, text, org, scale=0.9, col=(255, 255, 255), th=2):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), th + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, col, th, cv2.LINE_AA)


def compose(clips, plots, tau, mode, xr):
    canvas = np.zeros((H, W, 3), np.uint8)
    for i, (c, (bg, x0, x1, yb0, yb1)) in enumerate(zip(clips, plots)):
        v = c.frame(tau)
        if 0 <= tau <= 0.5:
            cv2.rectangle(v, (0, 0), (VW - 1, VH - 1), (0, 0, 255), 8)
            put(v, 'HIT', (VW // 2 - 40, VH - 25), 1.0, (0, 0, 255), 3)
        if -c.th_rel - 0.25 <= tau <= -c.th_rel + 0.5:
            put(v, 'box laid on the belt', (20, 125), 0.8, (0, 200, 255), 2)
        put(v, f'{c.ctrl}', (20, 45), 1.4, (0, 255, 255), 3)
        put(v, f'{c.label}', (20, 85), 0.7, (220, 220, 220), 2)
        put(v, f't = {tau:+.2f} s', (VW - 250, 45), 1.0)
        canvas[0:VH, i * VW:(i + 1) * VW] = v
        p = bg.copy()
        xc = int(round(x0 + (tau - xr[0]) / (xr[1] - xr[0]) * (x1 - x0)))
        cv2.line(p, (xc, int(PH - yb1)), (xc, int(PH - yb0)), (0, 0, 0), 2)
        canvas[VH:VH + PH, i * VW:(i + 1) * VW] = p
    put(canvas, mode, (W // 2 - 190, VH - 12), 0.9, (255, 255, 255), 2)
    return canvas


def card(lines, n):
    img = np.zeros((H, W, 3), np.uint8)
    for i, (t, s, c) in enumerate(lines):
        put(img, t, (80, 200 + 70 * i), s, c, 2)
    return [img] * n


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--a', default='box25_adrc_r2'); ap.add_argument('--impact-a', type=float, default=55.8, help='IMU event (s from the bag start): the box laid on the belt')
    ap.add_argument('--b', default='box25_pid_r2'); ap.add_argument('--impact-b', type=float, default=45.7, help='IMU event of run b')
    ap.add_argument('--offset', type=float, default=-0.002)
    ap.add_argument('--out', default=os.path.join(HERE, 'results', 'video'))
    a = ap.parse_args()
    clips = [Clip(a.a, a.impact_a, a.offset), Clip(a.b, a.impact_b, a.offset)]
    ylim = (min(c.y[(c.y_t > -PRE) & (c.y_t < POST)].min() for c in clips) - 3, max(c.y[(c.y_t > -PRE) & (c.y_t < POST)].max() for c in clips) + 3)
    wl = max(np.abs(c.w[(c.w_t > -PRE) & (c.w_t < POST)]).max() for c in clips) * 1.1
    xr = (-PRE, POST)
    plots = [plot_bg(c, ylim, (-wl, wl), xr) for c in clips]
    name = f'box_impact_{a.a}_vs_{a.b}'
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, name + '.mp4')
    vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'avc1'), 30, (W, H))
    if not vw.isOpened():
        raise SystemExit('H.264 writer not available')
    title = card([('Box impact: ' + clips[0].ctrl + ' (left) and ' + clips[1].ctrl + ' (right), tuned profile', 1.3, (255, 255, 255)),
                  ('13 Nov 2026, belt 1.0 km/h, 300x120x25 mm box dropped from the LEFT, lengthwise, left wheel track', 0.9, (220, 220, 220)),
                  ('OAK-D camera 120 fps; plots: lateral y of the lidar pose and controller command w_cmd from the bags', 0.9, (220, 220, 220)),
                  ('t = 0: the box reaches the front wheels (first strong IMU acceleration after the box is laid; about +-50 ms)', 0.9, (220, 220, 220)),
                  ('Part 1: real time.  Part 2: 0.25x slow motion', 0.9, (0, 255, 255))], 60)
    for f in title:
        vw.write(f)
    taus = np.arange(-PRE, POST + 1e-9, 1 / 30)
    still = None
    for tau in taus:
        fr = compose(clips, plots, tau, 'REAL TIME', xr)
        vw.write(fr)
        if still is None and tau >= 0.1:
            still = fr
    for f in card([('Part 2: 0.25x slow motion', 1.3, (0, 255, 255)), (f'{-SPRE:.0f} s .. +{SPOST:.0f} s around the front-wheel hit', 0.9, (220, 220, 220))], 45):
        vw.write(f)
    for tau in np.arange(-SPRE, SPOST + 1e-9, 1 / 120):
        vw.write(compose(clips, plots, tau, '0.25x SLOW MOTION', xr))
    vw.release()
    cv2.imwrite(os.path.join(a.out, name + '_still.png'), still)
    cap = cv2.VideoCapture(path)
    print(path, os.path.getsize(path) / 1e6, 'MB', int(cap.get(cv2.CAP_PROP_FRAME_COUNT)), 'frames', cap.get(cv2.CAP_PROP_FPS), 'fps',
          ''.join(chr((int(cap.get(cv2.CAP_PROP_FOURCC)) >> (8 * i)) & 0xFF) for i in range(4)))
    print('sync points (s from the bag start; box laid -> hit): ' + '; '.join(f'{c.label} {c.te_laid:.2f} -> {c.te:.2f} (+{c.th_rel:.2f} s)' for c in clips))


if __name__ == '__main__':
    main()
