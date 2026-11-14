#!/usr/bin/env python3
"""Fig. A.1: OAK-D ground-truth camera. (a) one full frame before the belt start (box25_pid_r2, nobody in view) with the detected robot tag (ID 0) and
the reference tag on the treadmill rail (ID 3) outlined; (b)-(g) a box impact (box25_adrc_r2, first hit), cropped to the belt so that the seated operator
(left of the treadmill) is outside the crop; t = 0 at the front-wheel hit (first IMU z > 3 m/s^2 after the box was laid, box_hits_20261113.find_hits).
Detection as robot_tag.py: OpenCV aruco DICT_APRILTAG_36h11, sub-pixel corner refinement. Frames are the recorded MJPEG frames, unprocessed
(grey levels as recorded)."""
import csv
import os

import numpy as np
from figcommon import DOUBLE, MM, analysis_path, plt, save

analysis_path()
import cv2  # noqa: E402
import box_20261113 as bx  # noqa: E402
import box_hits_20261113 as bh  # noqa: E402
import robot_tag as rt  # noqa: E402

GT = os.path.expanduser('~/erdem_jackal_data/ground_truth')
OFF = -0.002                         # robot - PC clock offset on 13 Nov [s] (as build_dataset.CAM_OFFSET_13NOV)
FULL_RUN, FULL_BEFORE = 'box25_pid_r2', 2.0      # full frame: belt start - 2 s
SEQ_RUN, SEQ_T = 'box25_adrc_r2', (-0.5, 0.0, 0.25, 0.5, 0.7, 1.0)
CROP = (580, 1100, 300, 800)         # x0, x1, y0, y1 [px] of the 1280 x 800 frame: belt and robot only (operator's feet end at x ~565 px)


class Video:
    def __init__(self, lab):
        self.R = bx.load(lab, OFF)
        d = f'{GT}/{lab}_oakd'
        self.tw = np.array([float(r['t_wall_s']) for r in csv.DictReader(open(d + '/frames.csv'))])
        self.offs = rt.frame_offsets(d + '/video.mjpeg')
        self.f = open(d + '/video.mjpeg', 'rb')

    def frame(self, tbag):
        i = int(np.argmin(np.abs(self.tw - (self.R['t0'] + tbag - OFF))))
        self.f.seek(self.offs[i])
        return cv2.imdecode(np.frombuffer(self.f.read(self.offs[i + 1] - self.offs[i]), np.uint8), cv2.IMREAD_GRAYSCALE)


def detect(img):
    dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    p = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create') else cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    c, ids, _ = cv2.aruco.detectMarkers(img, dic, parameters=p)
    return {} if ids is None else {int(i): cc.reshape(4, 2) for cc, i in zip(c, ids.ravel())}


fig = plt.figure(figsize=(DOUBLE * MM, 66 * MM))
gs = fig.add_gridspec(2, 5, width_ratios=[1.6, 1.6, 1, 1, 1], left=0.005, right=0.995, top=0.94, bottom=0.01, wspace=0.04, hspace=0.16)
axa = fig.add_subplot(gs[:, :2])
V = Video(FULL_RUN)
img = V.frame(V.R['belt'][0] - FULL_BEFORE)
axa.imshow(img, cmap='gray', vmin=0, vmax=255, interpolation='none')
tags = detect(img)
for tid, lab in ((0, 'ID 0 (robot)'), (3, 'ID 3 (reference)')):
    if tid not in tags:
        raise SystemExit(f'{FULL_RUN}: tag {tid} not detected in the full frame')
    c = tags[tid]
    axa.add_patch(plt.Polygon(c, closed=True, fill=False, ec='#ffb000', lw=1.0))
    x, y = c[:, 0].max() + 12, c[:, 1].min()
    axa.annotate(lab, (c[:, 0].mean(), c[:, 1].mean()), xytext=(x + 60, y - 40 if tid == 3 else y + 140), color='#ffb000', fontsize=7,
                 arrowprops=dict(arrowstyle='-', color='#ffb000', lw=0.6))
x0, x1, y0, y1 = CROP
axa.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec='white', lw=0.6, ls='--'))
axa.set_title('(a) camera view before the belt start', loc='left')
axa.axis('off')

S = Video(SEQ_RUN)
hits, _ = bh.find_hits(S.R)
th = hits[0]['hit']
for k, dt in enumerate(SEQ_T):
    ax = fig.add_subplot(gs[k // 3, 2 + k % 3])
    ax.imshow(S.frame(th + dt)[y0:y1, x0:x1], cmap='gray', vmin=0, vmax=255, interpolation='none')
    ax.set_title(f'({chr(98 + k)}) {dt:+.2f} s'.replace('-', '\u2212'), loc='left')
    ax.axis('off')
save(fig, 'figA_camera')
print(f'full frame t = {V.R["belt"][0] - FULL_BEFORE:.2f} s ({FULL_RUN}); sequence hit {th:.2f} s ({SEQ_RUN}); tags {sorted(tags)}')
