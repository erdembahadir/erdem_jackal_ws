#!/usr/bin/env python3
"""Fig. 6: one box hit, ADRC (box25_adrc_r2) against tuned PID (box25_pid_r2), traces on ONE time axis (t = 0 at the front-wheel hit, the first IMU z > 3 m/s^2 after the box was laid):
(a) yaw (lidar), (b) lateral position (OAK-D tag, treadmill frame, along the camera's own lateral axis; lidar thin), (c) yaw-rate command,
(d) IMU roll, (e) IMU pitch (relative to the quiet period before the box was laid), (f) lidar y innovation = lidar pose y minus the EKF estimate just before that pose is fused
(approximation: the prior is read from the published estimate, the last sample before the pose message arrives; the pose carries the 0.16 s age), (g) supervisor state (lanes) with barrier / fault events.
The camera frames are in the supplementary video (analysis/disturbance/results/video/)."""
import numpy as np
from matplotlib.patches import Patch
from figcommon import DOUBLE, SINGLE, COL, MM, analysis_path, plt, save

analysis_path()
import box_20261113 as bx  # noqa: E402
import box_video as bv  # noqa: E402
import drops  # noqa: E402

STATE_COL = {'normal': '#c7e9c0', 'monitor': '#e0e0e0', 'hold': '#fdd49e', 'fault_track': '#fb6a4a', 'fault_walk': '#cb181d', 'fault_stopped': '#67000d', 'estop': '#67000d'}
TW = (-3.0, 10.0)
fig = plt.figure(figsize=(DOUBLE * MM, 128 * MM), layout='constrained')
gs = fig.add_gridspec(3, 3, height_ratios=[1, 1, 0.62])
axs = [fig.add_subplot(gs[i // 3, i % 3]) for i in range(6)]
axs.append(fig.add_subplot(gs[2, :]))
lanes = []
for c, lab, ev in (('adrc', 'box25_adrc_r2', 55.8), ('pid', 'box25_pid_r2', 45.7)):
    cl = bv.Clip(lab, ev, -0.002)
    R = cl.R
    u, v, ru, rv = bx.axes_from_motion(R)
    base = (cl.te_laid - 5, cl.te_laid - 1)

    def rel(t, x):
        xs = drops._movmed(x, max(1, int(round(0.25 / np.median(np.diff(t))))))
        k = (t >= base[0]) & (t <= base[1])
        return xs - np.nanmedian(xs[k])
    inw = lambda t: (t > TW[0]) & (t < TW[1])
    tl = R['lid_t'] - cl.te; k = inw(tl)
    axs[0].plot(tl[k], rel(R['lid_t'], R['lid'][:, 2])[k], color=COL[c], label=cl.ctrl)
    tc = R['cam_t'] - cl.te; kc = inw(tc)
    axs[1].plot(tc[kc], rel(R['cam_t'], R['cam'][:, :2] @ v)[kc], color=COL[c], label=f'{cl.ctrl}, camera')
    axs[1].plot(tl[k], rel(R['lid_t'], R['lid'][:, 1])[k], color=COL[c], lw=0.6, alpha=0.6, label=f'{cl.ctrl}, lidar')
    kw = inw(cl.w_t)
    axs[2].plot(cl.w_t[kw], cl.w[kw], color=COL[c], label=cl.ctrl)
    ti = R['imu_t'] - cl.te; ki = inw(ti)
    for j in (0, 1):                                   # roll, pitch of the IMU
        axs[3 + j].plot(ti[ki], rel(R['imu_t'], R['imu_rp'][:, j])[ki], color=COL[c], lw=0.8, label=cl.ctrl)
    # lidar innovation in y: pose y - the last published estimate before the pose message arrives
    te_, ye = R['est_t'], R['est'][:, 1]
    idx = np.clip(np.searchsorted(te_, R['lid_t']) - 1, 0, len(te_) - 1)
    inno = R['lid'][:, 1] - ye[idx]
    axs[5].plot(tl[k], (inno - np.median(inno[(R['lid_t'] >= base[0]) & (R['lid_t'] <= base[1])]))[k], color=COL[c], marker='.', ms=3, lw=0.7, label=cl.ctrl)
    lanes.append((cl, R, c))
for ax, t, yl in zip(axs[:6], ('(a) yaw', '(b) lateral position', '(c) yaw-rate command', '(d) IMU roll', '(e) IMU pitch', '(f) lidar y innovation'),
                     ('yaw [deg]', 'y [mm]', '$w_{cmd}$ [rad/s]', 'roll [deg]', 'pitch [deg]', 'pose $-$ EKF [mm]')):
    ax.axvline(0, color='0.6', lw=0.5); ax.set_xlim(*TW); ax.set_ylabel(yl); ax.set_title(t, loc='left')
for ax in axs[3:6]:
    ax.set_xlabel('time from the hit [s]')
for ax in axs[:3]:
    ax.tick_params(labelbottom=True)
axs[1].legend(frameon=False, ncol=2, loc='upper center', bbox_to_anchor=(0.5, -0.22), fontsize=7)
axs[0].legend(frameon=False, loc='lower right')
ax = axs[6]
for i, (cl, R, c) in enumerate(lanes):
    st, ts = R['sup'], R['sup_t'] - cl.te
    for a in range(len(st)):
        t0_, t1_ = ts[a], ts[a + 1] if a + 1 < len(ts) else ts[a] + 0.1
        if t1_ < TW[0] or t0_ > TW[1]:
            continue
        ax.barh(i, t1_ - t0_, left=t0_, height=0.7, color=STATE_COL.get(st[a], '#bdbdbd'), edgecolor='none')
    for t, m in R['ev']:
        if m.startswith(('barrier', 'estop', 'fault')) and TW[0] < t - cl.te < TW[1]:
            ax.plot([t - cl.te], [i + 0.42], marker='v', color='k', ms=3.5, lw=0)
ax.set_yticks(range(len(lanes))); ax.set_yticklabels([cl.ctrl for cl, _, _ in lanes]); ax.set_xlim(*TW); ax.axvline(0, color='0.6', lw=0.5)
ax.set_xlabel('time from the hit [s]'); ax.set_title('(g) supervisor state (black triangles: barrier / estop / fault events)', loc='left')
ax.legend(handles=[Patch(color=STATE_COL[s], label=s) for s in ('normal', 'monitor', 'hold', 'fault_track', 'fault_stopped')], frameon=False, ncol=5, loc='upper center',
          bbox_to_anchor=(0.5, -0.45), fontsize=7)
save(fig, 'fig6_box_frames')
