#!/usr/bin/env python3
"""Fig. 1: experimental setup. (a) the treadmill with the robot and the box (photo, cropped to the treadmill: the background with lab furniture and a trolley case is cut off),
(b) the robot close-up with the robot tag ID 0 and the box, (c) the OAK-D's view along the belt (camera in the foreground, reference tag ID 3 on the wall), (d) schematic top view.
Photos: paper/figures/photos_raw/ (originals, 13-14 Nov 2026); processed crops are written to paper/figures/photos/. No faces in the photos; nothing personal is left after the crops."""
import os
import sys

import matplotlib.patches as mp
import numpy as np
from figcommon import FIG, MM, plt, save

sys.path.append('/usr/lib/python3/dist-packages')
import cv2  # noqa: E402

RAW = os.path.join(FIG, 'photos_raw'); OUT = os.path.join(FIG, 'photos')
PANELS = [  # file, crop (x0, y0, x1, y1) in pixels of the original, title
    ('setup_00_42_45_b.jpeg', (20, 230, 1150, 1060), '(a) setup'),
    ('setup_00_42_44.jpeg', (0, 0, 1200, 1450), '(b) robot, tag ID 0, box'),
    ('setup_00_42_37.jpeg', (0, 0, 1200, 1600), '(c) camera view (OAK-D)'),
]


def load(fn, crop, width_px=1200):
    im = cv2.imread(os.path.join(RAW, fn))
    x0, y0, x1, y1 = crop
    im = im[y0:y1, x0:x1]
    s = width_px / im.shape[1]
    im = cv2.resize(im, (width_px, int(im.shape[0] * s)), interpolation=cv2.INTER_AREA)
    os.makedirs(OUT, exist_ok=True)
    cv2.imwrite(os.path.join(OUT, fn.replace('.jpeg', '_crop.jpg')), im, [cv2.IMWRITE_JPEG_QUALITY, 90])   # re-encoded: no EXIF / metadata
    return im[:, :, ::-1]


fig = plt.figure(figsize=(190 * MM, 118 * MM))
ims = [load(f, c) for f, c, _ in PANELS]
ar = [im.shape[1] / im.shape[0] for im in ims]
h = 0.50; tot = sum(a * h * (118 / 190) for a in ar)
gap = (1 - tot) / (len(ims) + 1)
x = gap
for im, a, (_, _, t) in zip(ims, ar, PANELS):
    w = a * h * (118 / 190)
    ax = fig.add_axes([x, 0.45, w, h]); ax.imshow(im); ax.set_xticks([]); ax.set_yticks([]); ax.set_title(t, fontsize=7)
    x += w + gap
ax = fig.add_axes([0.12, 0.0, 0.76, 0.36])
ax.add_patch(mp.Rectangle((-0.75, -0.25), 1.5, 0.5, fc='0.85', ec='k', lw=0.6))
ax.add_patch(mp.Rectangle((0.75, -0.35), 0.15, 0.7, fc='0.6', ec='k', lw=0.6)); ax.text(0.83, 0.40, 'hood / console', ha='center', fontsize=6)
ax.add_patch(mp.Rectangle((-0.224, -0.215), 0.508, 0.43, fc='#ffe9a8', ec='k', lw=0.8)); ax.text(-0.10, -0.16, 'robot', ha='center', va='center', fontsize=7)
ax.add_patch(mp.Circle((0.03, 0.0), 0.05, fc='none', ec='k', lw=0.6)); ax.text(0.03, -0.09, 'lidar', ha='center', fontsize=5)
ax.add_patch(mp.Rectangle((0.38, 0.12), 0.30, 0.06, fc='#3a9a5b', ec='k', lw=0.5)); ax.text(0.53, 0.06, 'box, left track (lengthwise),\ncarried by the belt', ha='center', va='top', fontsize=5)
ax.annotate('', xy=(-0.65, -0.32), xytext=(-0.35, -0.32), arrowprops=dict(arrowstyle='->', lw=0.8)); ax.text(-0.5, -0.40, 'belt motion', ha='center', fontsize=6)
ax.annotate('', xy=(0.4, 0.0), xytext=(0.03, 0.0), arrowprops=dict(arrowstyle='->', lw=0.8, color='b')); ax.text(0.42, 0.02, 'x', color='b', fontsize=7)
ax.annotate('', xy=(0.03, 0.22), xytext=(0.03, 0.0), arrowprops=dict(arrowstyle='->', lw=0.8, color='b')); ax.text(0.05, 0.13, 'y', color='b', fontsize=7)
ax.plot([-1.25], [0.0], marker='s', color='k'); ax.text(-1.25, 0.07, 'OAK-D', ha='center', fontsize=6)
ax.plot([0.95], [0.30], marker='s', color='g', ms=4); ax.text(1.05, 0.30, 'ref. tag ID 3', ha='left', fontsize=5, color='g')
ax.set_xlim(-1.4, 1.35); ax.set_ylim(-0.48, 0.48); ax.set_aspect('equal'); ax.axis('off'); ax.set_title('(d) top view (schematic, not to scale)', fontsize=7)
save(fig, 'fig1_setup')
