#!/usr/bin/env python3
"""Fig. 6: one box hit, ADRC (box25_adrc_r2) against tuned PID (box25_pid_r2), traces only: (a) yaw (lidar), (b) lateral position (OAK-D tag, treadmill frame, along the camera's own lateral axis;
the lidar pose thin), (c) yaw-rate command; t = 0 at the front-wheel hit (first IMU z > 3 m/s^2 after the box was laid); all relative to the quiet period before the box was laid.
The camera frames are in the supplementary video (analysis/disturbance/results/video/); in still frames the difference is too small to see and the operator enters the view."""
import numpy as np
from figcommon import DOUBLE, SINGLE, COL, MM, analysis_path, plt, save

analysis_path()
import box_20261113 as bx  # noqa: E402
import box_video as bv  # noqa: E402
import drops  # noqa: E402

fig, axs = plt.subplots(1, 3, figsize=(DOUBLE * MM, 60 * MM), layout='constrained')
for c, lab, ev in (('adrc', 'box25_adrc_r2', 55.8), ('pid', 'box25_pid_r2', 45.7)):
    cl = bv.Clip(lab, ev, -0.002)
    R = cl.R
    u, v, ru, rv = bx.axes_from_motion(R)
    base = (cl.te_laid - 5, cl.te_laid - 1)
    def rel(t, x):
        xs = drops._movmed(x, max(1, int(round(0.25 / np.median(np.diff(t))))))
        k = (t >= base[0]) & (t <= base[1])
        return xs - np.nanmedian(xs[k])
    tl = R['lid_t'] - cl.te
    k = (tl > -3) & (tl < 10)
    axs[0].plot(tl[k], rel(R['lid_t'], R['lid'][:, 2])[k], color=COL[c], label=cl.ctrl)
    tc = R['cam_t'] - cl.te; kc = (tc > -3) & (tc < 10)
    axs[1].plot(tc[kc], rel(R['cam_t'], R['cam'][:, :2] @ v)[kc], color=COL[c], label=f'{cl.ctrl}, camera')
    axs[1].plot(tl[k], rel(R['lid_t'], R['lid'][:, 1])[k], color=COL[c], lw=0.6, alpha=0.6, label=f'{cl.ctrl}, lidar')
    kw = (cl.w_t > -3) & (cl.w_t < 10)
    axs[2].plot(cl.w_t[kw], cl.w[kw], color=COL[c], label=cl.ctrl)
for ax, t, yl in zip(axs, ('(a) yaw', '(b) lateral position', '(c) yaw-rate command'), ('yaw [deg]', 'y [mm]', '$w_{cmd}$ [rad/s]')):
    ax.axvline(0, color='0.6', lw=0.5); ax.set_xlabel('time from the front-wheel hit [s]'); ax.set_ylabel(yl); ax.set_title(t)
axs[1].legend(frameon=False, ncol=2, loc='upper center', bbox_to_anchor=(0.5, -0.30), fontsize=7); axs[0].legend(frameon=False, loc='lower right')
save(fig, 'fig6_box_frames')
