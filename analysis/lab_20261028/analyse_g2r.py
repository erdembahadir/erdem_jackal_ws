"""G2r (28 Oct, after the A-C fixes, with manual tests): segments, fault_track evaluation, plots.  Run load_g2.py on the bag first
(g2r.npz).  Segments from the data (belt speed = wheels - lidar dx/dt; disturbances from IMU / lidar rejects).  Writes
g2r_segments.md, g2r_overview.png, g2r_fault_track.png."""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

SP = 0.03
d = np.load('g2r.npz'); T0 = d['est'][0, 0]
G, L, E, I, B, S, H = d['dbg'], d['lidar'], d['est'], d['imu'], d['belt'], d['sup'], d['estop_hw']
gt, lt, et, it, bt, st, ht = (X[:, 0] - T0 for X in (G, L, E, I, B, S, H))
SEG = [(109.9, 163.7, 'engaged, platform e-stop ACTIVE (belt stopped)'), (163.7, 171.4, 'e-stop released, belt 0'),
       (171.4, 178, 'belt start 0 -> 0.27'), (178, 215, 'steady 0.27'), (215, 222, 'small yaw / y disturbances (manual?)'),
       (222, 228, 'up to 0.40'), (228, 253, 'steady 0.40'), (253, 264, 'up to 0.79 (FTMS 2.7 km/h)'), (264, 268, 'SAT at 0.79 > v_max'),
       (268, 277, 'down 0.79 -> 0.27 (console decreases)'), (277, 282, 'steady 0.27'), (282, 289.7, 'up to 0.445'),
       (289.7, 293, 'disturbance 1 (push, IMU 3 m/s^2)'), (294.3, 298.6, 'lateral push -> lateral_limit -> fault_track'),
       (298.6, 302.3, 'fault_track, steady 0.445'), (302.3, 306.5, 'fault_track, disturbances (IMU up to 5.9 m/s^2)'),
       (306.5, 317.3, 'fault_track, 0.445 (one more y / yaw disturbance)'), (317.3, 323.4, 'fault_track, belt stopped (console) -> fault_stopped')]


def metrics(a, b):
    g = (gt >= a) & (gt < b); l = (lt >= a) & (lt < b); s = (st >= a) & (st < b)
    lx, ly, lyaw = 1e3 * (L[l, 1] - SP), 1e3 * L[l, 2], np.degrees(L[l, 3])
    w = np.where(l)[0]; vg = np.diff(L[w, 1]) / np.diff(L[w, 0])
    vw = np.array([E[(E[:, 0] >= L[p, 0]) & (E[:, 0] < L[q, 0]), 8].mean() for p, q in zip(w[:-1], w[1:])])
    pk = lambda v: v[np.argmax(np.abs(v))]
    bad = np.where(np.abs(lx) >= 10)[0]
    settle = '' if not len(bad) else ('never' if bad[-1] + 1 >= len(lx) else f'{lt[l][bad[-1] + 1] - a:.1f}')
    return [f'{a:.0f}-{b:.0f}', f'{pk(lx):+.0f} / {np.sqrt(np.mean(lx**2)):.1f}', f'{pk(ly):+.0f} / {np.sqrt(np.mean(ly**2)):.1f}',
            f'{pk(lyaw):+.1f} / {np.sqrt(np.mean(lyaw**2)):.2f}', settle, f'{np.nanmean(vw - vg):.2f}', f'{G[g, 4].std():.3f}',
            f'{G[g, 5].min():+.2f}..{G[g, 5].max():.2f}', f'{np.abs(G[g, 6]).max():.3f}', f'{100 * G[g, 12].mean():.0f}',
            f'{100 * np.mean(G[g, 17] == 0):.0f}', f'{int(np.sum(np.diff(G[g, 17]) != 0))}', f'{100 * G[g, 14].mean():.0f}']


hdr = ['segment', 't [s]', 'x err peak / RMS [mm]', 'y peak / RMS [mm]', 'yaw peak / RMS [deg]', 'back in +-10 mm after [s]',
       'belt (wheels - lidar) [m/s]', 'vb_hat std', 'v_cmd [m/s]', '|w| max', 'v sat %', 'mode run %', 'mode switches', 'est valid %']
with open('g2r_segments.md', 'w') as f:
    f.write('| ' + ' | '.join(hdr) + ' |\n|' + '---|' * len(hdr) + '\n')
    for a, b, n in SEG:
        f.write(f'| {n} | ' + ' | '.join(metrics(a, b)) + ' |\n')
print(open('g2r_segments.md').read())


def shade(ax):
    for k, (a, b, n) in enumerate(SEG):
        ax.axvspan(a, b, color='0.88' if k % 2 else '0.8', lw=0)


fig, ax = plt.subplots(4, 1, figsize=(15, 12), sharex=True)
for x in ax: shade(x)
ax[0].step(bt, B[:, 1], where='post', color='k', label='FTMS (console setpoint)'); ax[0].plot(gt, G[:, 4], lw=0.6, label='vb_hat')
ax[0].plot(gt, G[:, 5], lw=0.6, label='v_cmd'); ax[0].axhline(0.7, color='r', ls=':', label='v_max'); ax[0].legend(fontsize=8, ncol=4, loc='upper left')
ax[0].step(ht, 0.05 * H[:, 1] - 0.08, where='post', color='m', label='platform e-stop'); ax[0].set_ylabel('m/s')
for a, b, n in SEG: ax[0].text((a + b) / 2, 0.85, n, rotation=90, fontsize=6, ha='center', va='top')
ax[0].set_ylim(-0.1, 0.9)
ax[1].plot(lt, 1e3 * (L[:, 1] - SP), lw=0.6, label='x err (lidar)'); ax[1].axhline(100, color='r', ls=':'); ax[1].axhline(-100, color='r', ls=':')
ax[1].set_ylim(-200, 100); ax[1].set_ylabel('mm'); ax[1].legend(fontsize=8)
ax[2].plot(lt, 1e3 * L[:, 2], lw=0.6, label='y (lidar)'); ax[2].axhline(30, color='r', ls=':'); ax[2].axhline(-30, color='r', ls=':')
ax[2].set_ylim(-45, 45); ax[2].set_ylabel('mm'); ax[2].legend(fontsize=8)
ax[3].plot(lt, np.degrees(L[:, 3]), lw=0.6, label='yaw (lidar) [deg]'); ax[3].plot(gt, G[:, 17], lw=0.6, label='mode (0 run, 1 low, 3 dis)')
sup = d['s_supervisor_status']; ft = (d['s_supervisor_status_t'] - T0)[np.char.startswith(sup.astype(str), 'fault')]
if len(ft): ax[3].axvspan(ft[0], ft[-1], color='r', alpha=0.15, label='fault_track / stopped')
ax[3].set_ylim(-4, 8); ax[3].legend(fontsize=8); ax[3].set_xlabel('s since bag start (18:31:19.7 local)'); ax[3].set_xlim(105, 340)
fig.suptitle('G2r, 28 Oct (lidar_time_offset 0.19, v_min_sched 0.15, FF filter 0.3 s, fault_track)'); fig.tight_layout(); fig.savefig('g2r_overview.png', dpi=105)

fig, ax = plt.subplots(4, 1, figsize=(13, 10), sharex=True)
a0, a1 = 293.5, 326
w = (lt > a0) & (lt < a1); wg = (gt > a0) & (gt < a1); ws = (st > a0) & (st < a1)
ax[0].plot(lt[w], 1e3 * (L[w, 1] - SP), 'o-', ms=2, label='x err (lidar)'); ax[0].set_ylabel('mm'); ax[0].legend(fontsize=8)
ax[1].plot(lt[w], 1e3 * L[w, 2], 'o-', ms=2, label='y (lidar)'); ax[1].axhline(-30, color='r', ls=':'); ax[1].set_ylabel('mm'); ax[1].legend(fontsize=8)
ax[2].plot(lt[w], np.degrees(L[w, 3]), 'o-', ms=2, label='yaw (lidar) [deg]'); ax[2].legend(fontsize=8)
ax[3].plot(gt[wg], G[wg, 5], label='controller v_cmd'); ax[3].plot(st[ws], S[ws, 1], '--', label='supervisor out v'); ax[3].plot(st[ws], S[ws, 2] * 2, label='supervisor out w x2')
ax[3].plot(gt[wg], G[wg, 4], lw=0.8, label='vb_hat'); ax[3].step(bt, B[:, 1], where='post', color='k', label='FTMS setpoint'); ax[3].set_xlim(a0, a1); ax[3].legend(fontsize=8, ncol=3)
for t, e in zip(d['s_supervisor_event_t'] - T0, d['s_supervisor_event']):
    for x in ax: x.axvline(t, color='m', lw=0.7)
    ax[3].text(t, 0.55, e, rotation=90, fontsize=7, va='top')
ax[3].set_xlabel('s')
fig.suptitle('G2r: lateral push -> lateral_limit -> fault_track (station keeping continues) -> belt stopped -> fault_stopped'); fig.tight_layout(); fig.savefig('g2r_fault_track.png', dpi=105)
