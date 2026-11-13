#!/usr/bin/env python3
"""Fig. 4: belt start at 1.5 km/h (13 Nov fast15 runs, the runs with treadmill-frame camera data): x of the lidar pose, the EKF estimate and the OAK-D robot tag (along-belt axis)."""
import numpy as np
from figcommon import COL, MM, NAME, analysis_path, plt, save

analysis_path()
import box_20261113 as bx  # noqa: E402

fig, axs = plt.subplots(1, 3, figsize=(190 * MM, 55 * MM), sharey=True)
for ax, (c, lab) in zip(axs, (('pid', 'fast15_pid_r1'), ('smc', 'fast15_smc_r1'), ('adrc', 'fast15_adrc_r1'))):
    R = bx.load(lab, -0.002)
    u, v, ru, rv = bx.axes_from_motion(R)
    b0 = R['belt'][0]
    pre = lambda t: (t >= b0 - 4) & (t <= b0 - 0.5)
    tl, xl = R['lid_t'], R['lid'][:, 0]          # mm already
    te, xe = R['est_t'], R['est'][:, 0]
    tc = R['cam_t']; xc = R['cam'][:, :2] @ u
    for t, x, lbl, kw in ((tc, xc, 'camera (OAK-D tag)', dict(color='k', lw=0.6)), (tl, xl, 'lidar pose', dict(color=COL[c], lw=1.0)), (te, xe, 'EKF estimate', dict(color=COL[c], lw=0.8, ls='--'))):
        k = (t >= b0 - 3) & (t <= b0 + 25)
        ax.plot(t[k] - b0, x[k] - np.median(x[pre(t)]), label=lbl, **kw)
    ax.axvline(0, color='0.6', lw=0.5); ax.set_title(f'{NAME[c]} ({lab})'); ax.set_xlabel('time from the belt start [s]')
axs[0].set_ylabel('x from the pre-start position [mm]'); axs[0].legend(frameon=False, loc='lower right')
save(fig, 'fig4_beltstart')
