#!/usr/bin/env python3
"""Fig. 6: one box hit, ADRC (box25_adrc_r2) against tuned PID (box25_pid_r2): OAK-D frames around the front-wheel hit and the lateral y / w_cmd traces (same sync as box_video.py)."""
import numpy as np
from figcommon import COL, MM, analysis_path, plt, save

analysis_path()
import box_video as bv  # noqa: E402

TAUS = (-1.0, 0.5, 1.5, 3.0)
clips = [('adrc', bv.Clip('box25_adrc_r2', 55.8, -0.002)), ('pid', bv.Clip('box25_pid_r2', 45.7, -0.002))]
fig = plt.figure(figsize=(190 * MM, 120 * MM))
gs = fig.add_gridspec(3, 4, height_ratios=[1, 1, 0.9], hspace=0.25, wspace=0.05)
for r_, (c, cl) in enumerate(clips):
    for j, tau in enumerate(TAUS):
        ax = fig.add_subplot(gs[r_, j])
        img = cl.frame(tau)[:, :, ::-1]
        h, w = img.shape[:2]
        ax.imshow(img[int(0.28 * h):int(0.95 * h), int(0.42 * w):int(0.86 * w)])     # crop: robot and belt only (the operator at the left is cut off)
        ax.set_xticks([]); ax.set_yticks([])
        ax.set_title(f'{cl.ctrl}, t = {tau:+.1f} s', fontsize=7, color=COL[c])
axy = fig.add_subplot(gs[2, :2]); axw = fig.add_subplot(gs[2, 2:])
for c, cl in clips:
    k = (cl.y_t > -3) & (cl.y_t < 8); axy.plot(cl.y_t[k], cl.y[k],          # lidar y already in mm (box_20261113.load)
             color=COL[c], label=cl.ctrl)
    k = (cl.w_t > -3) & (cl.w_t < 8); axw.plot(cl.w_t[k], cl.w[k], color=COL[c], label=cl.ctrl)
for ax, yl in ((axy, 'lateral y, lidar [mm]'), (axw, 'w_cmd [rad/s]')):
    ax.axvline(0, color='0.6', lw=0.5); ax.set_xlabel('time from the front-wheel hit [s]'); ax.set_ylabel(yl)
    for tau in TAUS:
        ax.axvline(tau, color='0.85', lw=0.5, ls=':')
axw.legend(frameon=False)
save(fig, 'fig6_box_frames')
