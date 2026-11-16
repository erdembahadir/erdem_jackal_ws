#!/usr/bin/env python3
"""Fig. 4: belt start, console set to 1.5 km/h (measured 1.59 km/h, belt-speed estimate), 13 Nov fast15 runs (the protocol runs with treadmill-frame camera data):
x of the lidar pose, the EKF estimate and the OAK-D robot tag (along-belt axis)."""
import numpy as np
from figcommon import DOUBLE, SINGLE, COL, MM, NAME, analysis_path, fl, plt, rd, save

analysis_path()
import box_20261113 as bx  # noqa: E402

runs = {r['label']: r for r in rd('runs.csv')}
fig, axs = plt.subplots(1, 3, figsize=(DOUBLE * MM, 62 * MM), sharey=True, layout='constrained')
for ax, (c, lab) in zip(axs, (('pid', 'fast15_pid_r1'), ('smc', 'fast15_smc_r1'), ('adrc', 'fast15_adrc_r1'))):
    R = bx.load(lab, -0.002)
    u, v, ru, rv = bx.axes_from_motion(R)
    b0 = R['belt'][0]
    pre = lambda t: (t >= b0 - 4) & (t <= b0 - 0.5)
    series = ((R['cam_t'], R['cam'][:, :2] @ u, 'camera (OAK-D tag)', dict(color='k', lw=0.7)),
              (R['lid_t'], R['lid'][:, 0], 'lidar pose', dict(color=COL[c], lw=1.1)),
              (R['est_t'], R['est'][:, 0], 'EKF estimate', dict(color=COL[c], lw=0.9, ls='--')))
    for t, x, lbl, kw in series:
        k = (t >= b0 - 3) & (t <= b0 + 25)
        ax.plot(t[k] - b0, x[k] - np.median(x[pre(t)]), label=lbl, **kw)
    kmh = 3.6 * fl(runs[lab]['belt_speed_est_mps'])
    ax.axvline(0, color='0.6', lw=0.5); ax.set_title(f'{NAME[c]}, est. {kmh:.2f} km/h (1.5 set)'); ax.set_xlabel('time from the belt start [s]')
axs[0].set_ylabel('x from the pre-start position [mm]'); axs[0].legend(frameon=False, loc='lower right')
save(fig, 'fig4_beltstart')
