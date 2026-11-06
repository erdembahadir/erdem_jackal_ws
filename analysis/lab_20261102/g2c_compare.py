"""G2c_rep and G2c_rep2 (2 Nov) vs G2c (28 Oct): belt-start transient, steady state, spectra, belt speed, latency.
Belt start / stop without FTMS: wheel speed (mean of the wheels, 1 s average) above 50 mm/s for at least 5 s = belt running (the 28 Oct wind-up lurch is shorter); the lidar start is the
first 0.5 s average of x more than 5 mm behind its mean over the 5 s before the wheel start.  Both are checked against FTMS on G2c and G2c_rep2.
Steady window: belt start + 15 s .. belt stop - 3 s (for G2c this is the published 40-90 s within ~1 s).  x, y, yaw from the lidar pose."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from common import *

SP = v.SP
runs = {}
for name, lb in ((G2C, 'G2c'), (REP, 'G2c_rep'), (REP2, 'G2c_rep2')):
    d, n, t0 = read(name)
    lp = d['/treadmill/lidar_pose']; db = d['/treadmill/control_debug']; js = d['/j100_0948/platform/joint_states']; est = d['/treadmill/estimate']
    R = dict(t0=t0, tl=np.array([t - t0 for t, _ in lp]), x=1e3 * (np.array([m.x for _, m in lp]) - SP), y=1e3 * np.array([m.y for _, m in lp]), yaw=np.degrees([m.yaw for _, m in lp]),
             proc=np.array([m.latency_ms for _, m in lp]), s2r=np.array([1e3 * (t - (m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec)) for t, m in lp]),
             tj=np.array([t - t0 for t, _ in js]), w=1e3 * v.WHEEL_R * np.mean([m.velocity for _, m in js], axis=1),
             td=np.array([t - t0 for t, _ in db]), mode=np.array([m.mode for _, m in db]), vcmd=1e3 * np.array([m.v_cmd for _, m in db]), wcmd=np.array([m.w_cmd for _, m in db]), vb=1e3 * np.array([m.v_b_hat for _, m in db]),
             ex=1e3 * np.array([m.ex for _, m in db]), sat=np.array([m.sat_v for _, m in db]), valid=np.array([m.valid for _, m in db]),
             te=np.array([t - t0 for t, _ in est]), xe=1e3 * (np.array([m.x for _, m in est]) - SP), bvar=np.array([m.belt_speed_variance for _, m in est]))
    s = d['/treadmill/state']
    R['ftms'] = None
    if s:
        ts = np.array([t - t0 for t, _ in s]); sp = np.array([m.speed for _, m in s]); nz = np.where(sp > 0)[0]
        R['ftms'] = (ts[nz[0]], ts[nz[-1]], collections.Counter(np.round(sp, 3)).most_common(1)[0][0], ts[np.where(sp >= 0.27)[0][0]])
    wm = np.concatenate((np.zeros(49), ma(R['w'], 50)))
    run = wm > 50.0
    edges = np.flatnonzero(np.diff(np.concatenate(([0], run.astype(int), [0]))))
    spans = [(R['tj'][a], R['tj'][min(b, len(run) - 1)]) for a, b in zip(edges[::2], edges[1::2]) if R['tj'][min(b, len(run) - 1)] - R['tj'][a] >= 5.0]
    R['wheel_start'], R['wheel_stop'] = spans[0][0], spans[-1][1]
    tl, x = R['tl'], R['x']
    xm = np.concatenate((np.full(4, np.nan), ma(x, 5)))
    base = x[(tl > R['wheel_start'] - 6.5) & (tl < R['wheel_start'] - 1.5)].mean()
    k = np.where((tl > R['wheel_start'] - 5.0) & (xm < base - 5.0))[0]
    R['lidar_start'] = tl[k[0]] if len(k) else np.nan
    R['start'] = R['ftms'][0] if R['ftms'] else R['lidar_start']
    R['stop'] = R['ftms'][1] if R['ftms'] else R['wheel_stop'] - 1.0  # replaced below for rep by the median offset seen on the FTMS runs
    runs[lb] = R

print('--- belt start / stop detection [s from bag start]:')
off_start, off_stop = [], []
for lb, R in runs.items():
    f = R['ftms']
    print(f' {lb}: wheels > 50 mm/s {R["wheel_start"]:.2f} .. {R["wheel_stop"]:.2f}; lidar start {R["lidar_start"]:.2f}; FTMS first > 0 / last > 0 {f[0]:.2f} / {f[1]:.2f}, speed {f[2]} m/s' if f else f' {lb}: wheels > 50 mm/s {R["wheel_start"]:.2f} .. {R["wheel_stop"]:.2f}; lidar start {R["lidar_start"]:.2f}; no FTMS in the bag')
    if f:
        off_start.append(R['lidar_start'] - f[0]); off_stop.append(R['wheel_stop'] - f[1])
print(f' lidar start - FTMS first: {np.round(off_start, 2).tolist()}; wheel stop - FTMS last: {np.round(off_stop, 2).tolist()}')
R = runs['G2c_rep']
R['start'] = R['lidar_start'] - float(np.mean(off_start)); R['stop'] = R['wheel_stop'] - float(np.mean(off_stop))
print(f' G2c_rep belt start {R["start"]:.2f}, stop {R["stop"]:.2f} after removing those mean offsets: {R["stop"] - R["start"]:.1f} s of belt [inferred, not FTMS]')

rows = {}
for lb, R in runs.items():
    tl, x, y, yaw = R['tl'], R['x'], R['y'], R['yaw']
    act = R['mode'] != 'disengaged'; eng = R['td'][act][0]; dis = R['td'][act][-1]
    S, E = R['start'], R['stop']
    i0 = np.argmin(np.abs(tl - eng))
    be = (tl >= eng) & (tl < S - 1.0)
    i_b = (tl >= S) & (tl <= S + 15)
    pk = np.where(i_b)[0][np.argmax(np.abs(x[i_b]))]
    aft = np.where((tl >= S) & (tl <= S + 30) & (np.abs(x) >= 10.0))[0]
    rec10 = tl[aft[-1]] - S if len(aft) else 0.0
    aft5 = np.where((tl >= S) & (tl <= S + 30) & (np.abs(x) >= 5.0))[0]
    i_e = (tl >= E) & (tl <= E + 15)
    pe = np.where(i_e)[0][np.argmax(np.abs(x[i_e]))]
    st = (tl >= S + 15) & (tl <= E - 3)
    g = (R['td'] >= S + 15) & (R['td'] <= E - 3)
    e = (R['te'] >= S + 15) & (R['te'] <= E - 3)
    j = (R['tj'] >= S + 15) & (R['tj'] <= E - 3)
    t_st = tl[st]; xs = x[st]
    slope = np.polyfit(t_st, xs, 1)[0]
    belt = R['w'][j].mean() - slope
    f, A = periodogram(t_st, xs)
    band = (f > 1.0) & (f < 2.5)
    w_ = (f >= 0.02) & (f <= 5.0)
    lat = R['s2r'][st]
    modes = R['mode'][g]
    rows[lb] = {
        'engaged [s from bag start]': f'{eng:.1f}', 'x error at engage [mm]': f'{x[i0]:+.1f}', 'peak |x| from engage to belt start [mm]': f'{x[be][np.argmax(np.abs(x[be]))]:+.1f}' if be.any() else 'n/a',
        'belt start / stop [s]': f'{S:.1f} / {E:.1f}', 'steady window [s]': f'{S + 15:.0f}-{E - 3:.0f} ({E - S - 18:.0f})',
        'belt start: x peak [mm]': f'{x[pk]:+.1f}', 'time of the peak after start [s]': f'{tl[pk] - S:.1f}', 'recovery, last |x| >= 10 mm after start [s]': f'{rec10:.1f}', 'last |x| >= 5 mm within 30 s [s]': f'{tl[aft5[-1]] - S:.1f}' if len(aft5) else '0',
        'belt stop: x peak [mm]': f'{x[pe]:+.1f}',
        'x RMS / std / mean [mm]': f'{np.sqrt(np.mean(xs ** 2)):.2f} / {xs.std():.2f} / {xs.mean():+.2f}', 'x peak [mm]': f'{xs[np.argmax(np.abs(xs))]:+.1f}',
        'y RMS / peak [mm]': f'{np.sqrt(np.mean(y[st] ** 2)):.2f} / {y[st][np.argmax(np.abs(y[st]))]:+.1f}', 'yaw RMS / peak [deg]': f'{np.sqrt(np.mean(yaw[st] ** 2)):.3f} / {yaw[st][np.argmax(np.abs(yaw[st]))]:+.2f}',
        'x spectrum: largest bin 0.02-5 Hz [Hz, mm]': f'{f[w_][A[w_].argmax()]:.3f}, {A[w_].max():.2f}', 'largest bin in 1-2.5 Hz [Hz, mm]': f'{f[band][A[band].argmax()]:.2f}, {A[band].max():.2f}',
        'x at 1.67 Hz +- 0.05 [mm, largest bin]': f'{A[(f > 1.62) & (f < 1.72)].max():.2f}',
        'v_b_hat mean / std [mm/s]': f'{R["vb"][g].mean():.1f} / {R["vb"][g].std():.1f}', 'belt: wheels - lidar slope [mm/s]': f'{belt:.1f}', 'v_b_hat - belt [mm/s]': f'{R["vb"][g].mean() - belt:+.1f}',
        'FTMS speed [mm/s]': f'{1e3 * R["ftms"][2]:.0f}' if R['ftms'] else 'not recorded',
        'v_cmd std [mm/s]': f'{R["vcmd"][g].std():.1f}', 'wheel speed std [mm/s]': f'{R["w"][j].std():.1f}', 'mode run [%], switches': f'{100 * np.mean(modes == "run"):.0f}, {int(np.sum(modes[1:] != modes[:-1]))}',
        'v saturated / valid [%]': f'{100 * R["sat"][g].mean():.0f} / {100 * R["valid"][g].mean():.0f}', 'estimate vs lidar x RMS [mm]': f'{np.sqrt(np.mean((np.interp(t_st, R["te"][e], R["xe"][e]) - xs) ** 2)):.2f}',
        'latency, stamp to bag receive, mean / p95 [ms]': f'{lat.mean():.0f} / {np.percentile(lat, 95):.0f}', 'localizer latency_ms, mean / p95 [ms]': f'{R["proc"][st].mean():.0f} / {np.percentile(R["proc"][st], 95):.0f}',
    }
    R['spec'] = (f, A); R['eng'] = eng
    R['pk'] = x[pk]

labs = list(rows)
md = '| | ' + ' | '.join(labs) + ' |\n|---' + '|---' * len(labs) + '|\n' + ''.join('| ' + k + ' | ' + ' | '.join(rows[l][k] for l in labs) + ' |\n' for k in rows[labs[0]])
print(md)
open(f'{HERE}/g2c_compare.md', 'w').write(md)
G = runs['G2c']
s = (G['tl'] >= 40) & (G['tl'] < 90)
print(f'check, G2c published 40-90 s: x RMS {np.sqrt(np.mean(G["x"][s] ** 2)):.2f} mm (results table 2.0), y RMS {np.sqrt(np.mean(G["y"][s] ** 2)):.2f} (1.5), peak {G["x"][s][np.argmax(np.abs(G["x"][s]))]:+.1f} (-6.8)')
g = runs['G2c']; wind = (g['tl'] >= g['eng']) & (g['tl'] < g['start'] - 1)
print(f'G2c e-stop release window: x before release {g["x"][(g["tl"] > 11) & (g["tl"] < 12.2)].mean():+.1f} mm, peak after release {g["x"][(g["tl"] > 12.2) & (g["tl"] < 20)].max():+.1f} mm')
fig, ax = plt.subplots(3, 1, figsize=(11, 10))
for lb, R in runs.items():
    ax[0].plot(R['tl'] - R['start'], R['x'], lw=0.7, label=lb); ax[1].plot(R['tl'] - R['start'], R['x'], lw=0.8, label=lb)
    f, A = R['spec']; ax[2].semilogy(f, A, lw=0.9, label=lb)
ax[0].set_xlabel('s from belt start'); ax[0].set_ylabel('lidar x error [mm]'); ax[0].legend(fontsize=8); ax[0].set_title('whole run')
ax[1].set_xlim(-16, 20); ax[1].set_xlabel('s from belt start'); ax[1].set_ylabel('lidar x error [mm]'); ax[1].set_title('around the belt start; G2c shows the e-stop wind-up at about -11 s; G2c_rep start inferred')
ax[2].set_xlim(0, 5); ax[2].axvline(1.67, color='k', ls=':', lw=0.8); ax[2].set_xlabel('Hz'); ax[2].set_ylabel('x amplitude, steady window [mm]'); ax[2].legend(fontsize=8)
fig.tight_layout(); fig.savefig(f'{FIG}/g2c_compare.png', dpi=110)
