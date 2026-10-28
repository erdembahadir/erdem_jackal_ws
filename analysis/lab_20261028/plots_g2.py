"""G2 (28 Oct) plots: run python3 load_g2.py first.  Writes PNGs next to this file."""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

d = np.load('g2.npz'); T0 = d['est'][0, 0]
E, G, L, B, I = d['est'], d['dbg'], d['lidar'], d['belt'], d['imu']
et, gt, lt, bt, it = E[:, 0]-T0, G[:, 0]-T0, L[:, 0]-T0, B[:, 0]-T0, I[:, 0]-T0
SP = 0.03
SEG = [(13, 49, 'belt 0'), (92, 100, 'start 0->0.278'), (100, 124, 'steady 0.278'), (124, 131, 'up 0.278->0.417'),
       (131, 141, 'steady 0.417'), (141, 150, 'up 0.417->0.667'), (150, 153, 'steady 0.667 SAT'), (153, 156, 'down 0.667->0.278'),
       (156, 161, 'steady 0.278'), (161, 170, 'up 0.278->0.667'), (170, 175, 'steady 0.667 SAT'), (175, 179, 'down 0.667->0.278'),
       (179, 183.6, 'steady 0.278'), (183.6, 193, 'x pull (+30 mm)'), (195.9, 197.6, 'y push 1'), (197.6, 202, 'y push 2 -> fault')]


def shade(ax):
    for a, b, n in SEG:
        ax.axvspan(a, b, color='0.92' if SEG.index((a, b, n)) % 2 else '0.85', lw=0)


def ftms_step(ax, **kw):
    ax.step(bt, B[:, 1], where='post', **kw)


fig, ax = plt.subplots(5, 1, figsize=(15, 13), sharex=True)
for a in ax: shade(a)
ftms_step(ax[0], color='k', label='FTMS belt speed (1 Hz)')
ax[0].plot(gt, G[:, 4], lw=0.6, label='v_b_hat (EKF)')
ax[0].plot(gt, G[:, 5], lw=0.6, alpha=0.7, label='v_cmd')
ax[0].axhline(0.7, color='r', ls=':', label='v_max 0.7'); ax[0].set_ylabel('m/s'); ax[0].legend(loc='upper left', ncol=4, fontsize=8)
ax[1].plot(gt, 1e3*G[:, 1], lw=0.5, label='ex (estimate, 50 Hz)'); ax[1].plot(lt, 1e3*(L[:, 1]-SP), '.', ms=1.5, label='x - 0.03 (lidar pose, 10 Hz)')
ax[1].axhline(100, color='r', ls=':'); ax[1].axhline(-100, color='r', ls=':', label='abort +-10 cm'); ax[1].set_ylim(-500, 150)
ax[1].set_ylabel('x err mm'); ax[1].legend(loc='lower left', fontsize=8)
ax[2].plot(gt, 1e3*G[:, 2], lw=0.6, label='ey (estimate)'); ax[2].plot(lt, 1e3*L[:, 2], '.', ms=1.5, label='y (lidar)')
ax[2].axhline(30, color='r', ls=':', label='supervisor lateral limit ~30 mm (yaw 0)'); ax[2].axhline(-30, color='r', ls=':')
ax[2].set_ylim(-60, 60); ax[2].set_ylabel('y err mm'); ax[2].legend(loc='lower left', fontsize=8)
ax[3].plot(gt, np.degrees(G[:, 3]), lw=0.6, label='eyaw'); ax[3].plot(gt, G[:, 6]*10, lw=0.5, alpha=0.6, label='w_cmd x10 [rad/s]')
ax[3].set_ylim(-12, 12); ax[3].set_ylabel('deg'); ax[3].legend(loc='lower left', fontsize=8)
ax[4].plot(gt, G[:, 17], lw=0.8, label='mode (0 run, 1 low_speed, 3 disengaged)'); ax[4].plot(gt, G[:, 12]+1.5*0, lw=0.8, label='sat_v')
ax[4].plot(gt, 1-G[:, 14], lw=0.8, label='estimate invalid'); ax[4].legend(loc='upper left', fontsize=8); ax[4].set_xlabel('s since bag start (16:42:54.98 local)')
for a, b, n in SEG:
    ax[0].text((a+b)/2, 0.78, n, rotation=90, fontsize=6, ha='center', va='top')
fig.suptitle('G2, 28 Oct 2026: first real-robot station keeping on the running belt (engaged 12.7-222.4 s)')
fig.tight_layout(); fig.savefig('g2_overview.png', dpi=110)

# zoom: steady 0.278 oscillation
fig, ax = plt.subplots(4, 1, figsize=(13, 10), sharex=True)
w = (gt > 104) & (gt < 110); wl = (lt > 104) & (lt < 110); we = (et > 104) & (et < 110); wi = (it > 104) & (it < 110)
ax[0].plot(gt[w], 1e3*G[w, 1], label='ex estimate'); ax[0].plot(lt[wl], 1e3*(L[wl, 1]-SP), 'o-', ms=3, label='lidar x - 0.03'); ax[0].set_ylabel('mm'); ax[0].legend(fontsize=8)
ax[1].plot(gt[w], G[w, 5], label='v_cmd'); ax[1].plot(et[we], E[we, 8], label='v_wheel'); ax[1].plot(gt[w], G[w, 4], label='v_b_hat')
ax[1].axhline(0.278, color='k', ls=':', label='FTMS 0.278'); ax[1].set_ylabel('m/s'); ax[1].legend(fontsize=8, ncol=4)
ax[2].plot(gt[w], G[w, 7], label='ff (= v_b_hat)'); ax[2].plot(gt[w], G[w, 8], label='p_x'); ax[2].plot(gt[w], -G[w, 9], label='-i_x'); ax[2].set_ylabel('m/s'); ax[2].legend(fontsize=8)
ax[3].plot(it[wi], I[wi, 2], lw=0.6, label='IMU acc x'); ax[3].set_ylabel('m/s^2'); ax[3].legend(fontsize=8); ax[3].set_xlabel('s')
fig.suptitle('Steady 0.278 m/s: estimate vs lidar, commands, controller terms'); fig.tight_layout(); fig.savefig('g2_zoom_steady0278.png', dpi=110)

# zoom: fault
fig, ax = plt.subplots(4, 1, figsize=(13, 10), sharex=True)
a0, a1 = 193, 218
w = (gt > a0) & (gt < a1); wl = (lt > a0) & (lt < a1); wi = (it > a0) & (it < a1)
ax[0].plot(lt[wl], 1e3*L[wl, 1], 'o-', ms=2, label='x lidar'); ax[0].axhline(-0.70+0.254, color='r', ls=':'); ax[0].set_ylabel('x mm'); ax[0].legend(fontsize=8)
ax[0].axhline(1e3*(-0.70+0.254), color='r', ls='--', label='rear wheels at belt end')
ax[1].plot(lt[wl], 1e3*L[wl, 2], 'o-', ms=2, label='y lidar'); ax[1].plot(gt[w], 1e3*G[w, 2], lw=0.6, label='ey est'); ax[1].set_ylabel('y mm'); ax[1].legend(fontsize=8)
ax[2].plot(lt[wl], np.degrees(L[wl, 3]), 'o-', ms=2, label='yaw lidar'); ax[2].plot(it[wi], np.degrees(I[wi, 1]), lw=0.5, label='gyro z deg/s'); ax[2].set_ylim(-15, 45); ax[2].legend(fontsize=8)
sup = d['s_supervisor_status']; st = d['s_supervisor_status_t']-T0; ws = (st > a0) & (st < a1)
ax[3].plot(gt[w], G[w, 5], label='controller v_cmd'); S = d['sup']; sst = S[:, 0]-T0; wss = (sst > a0) & (sst < a1)
ax[3].plot(sst[wss], S[wss, 1], label='supervisor out v'); ax[3].plot(sst[wss], S[wss, 2], label='supervisor out w')
ftms_step(ax[3], color='k', label='FTMS'); ax[3].set_xlim(a0, a1); ax[3].legend(fontsize=8); ax[3].set_xlabel('s')
for t, e in zip(d['s_supervisor_event_t']-T0, d['s_supervisor_event']):
    for a in ax: a.axvline(t, color='m', lw=0.6)
    ax[3].text(t, 0.65, e, rotation=90, fontsize=6, va='top')
fig.suptitle('Second y push -> lateral limit -> fault walk 1.5 s -> ramp -> stopped; carried back'); fig.tight_layout(); fig.savefig('g2_zoom_fault.png', dpi=110)

# belt speed estimate vs FTMS and true belt speed from lidar + wheels
fig, ax = plt.subplots(2, 1, figsize=(13, 8), sharex=True)
xs = np.interp(et, lt, L[:, 1]); k = 5
vg = np.gradient(np.convolve(xs, np.ones(25)/25, 'same'), et)          # ground velocity, 0.25 s smoothing
vb_true = np.convolve(E[:, 8], np.ones(25)/25, 'same')*np.cos(E[:, 3]) - vg
ax[0].plot(et, vb_true, lw=0.5, alpha=0.7, label='belt speed from wheels - lidar dx/dt (0.25 s smoothing)')
ax[0].plot(gt, G[:, 4], lw=0.6, label='v_b_hat'); ftms_step(ax[0], color='k', label='FTMS'); ax[0].set_ylim(-0.1, 0.9); ax[0].set_xlim(88, 200); ax[0].legend(fontsize=8)
ax[1].plot(et, E[:, 8], lw=0.5, label='v_wheel'); ax[1].plot(gt, G[:, 5], lw=0.5, label='v_cmd'); ax[1].legend(fontsize=8); ax[1].set_xlabel('s')
fig.tight_layout(); fig.savefig('g2_belt_speed.png', dpi=110)
np.save('vb_true.npy', np.c_[et, vb_true])
print('ok')
