"""ZED body tracking A/B: validity from the journal copy (~/erdem_jackal_data/zed_journal_20261102.txt) against the bag times, then latency and noise for on vs off.
Lidar latency: stamp to bag receive of /treadmill/lidar_pose; localizer latency_ms as well.  Wander: 1 s MA of the lidar x."""
import datetime
import re

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from common import *

fmt = lambda t: datetime.datetime.fromtimestamp(t, datetime.timezone.utc).strftime('%H:%M:%S.%f')[:-3]
ev = []
for line in open(os.path.expanduser('~/erdem_jackal_data/zed_journal_20261102.txt')):
    m = re.search(r'\[(\d+\.\d+)\] \[[^\]]+\]: (.*)$', line.rstrip())
    if m:
        ev.append((float(m.group(1)), m.group(2)))
for t, s in ev:
    print(f'{fmt(t)} UTC  {s}')
stop = [t for t, s in ev if s == 'Stopping Body Tracking'][0]
start = [t for t, s in ev if s == 'Starting Body Tracking'][0]
print(f'disable call {fmt(stop)}, first enable call {fmt(start)}: tracking commanded off for {start - stop:.1f} s')
res = {}
for name, lb in ((AB_ON, 'on'), (AB_OFF, 'off')):
    d, n, t0 = read(name)
    lp = d['/treadmill/lidar_pose']; est = [(t, m) for t, m in d['/treadmill/estimate'] if m.valid]
    allm = [t for k, x in d.items() for t, _ in x]
    a, b = min(allm), max(allm)
    print(f'{lb}: bag {fmt(a)} .. {fmt(b)} ({b - a:.1f} s); before disable by {stop - b:+.1f} s, after disable by {a - stop:+.1f} s, before enable by {start - b:+.1f} s')
    tl = np.array([t for t, _ in lp]); x = 1e3 * np.array([m.x for _, m in lp]); y = 1e3 * np.array([m.y for _, m in lp])
    s2r = np.array([1e3 * (t - (m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec)) for t, m in lp]); pr = np.array([m.latency_ms for _, m in lp])
    te = np.array([t for t, _ in est]); xe = 1e3 * np.array([m.x for _, m in est])
    js = d['/j100_0948/platform/joint_states']; w = 1e3 * v.WHEEL_R * np.mean([m.velocity for _, m in js], axis=1)
    ei = d['/j100_0948/sensors/imu_0/data']
    res[lb] = dict(tl=tl - tl[0], x=x, y=y, s2r=s2r, pr=pr, te=te - te[0], xe=xe, d=d)
    def show(T=None):
        k = res[lb]['tl'] <= (T or 1e9); ke = res[lb]['te'] <= (T or 1e9)
        wx = wander_stats(res[lb]['tl'][k], x[k]); wy = wander_stats(res[lb]['tl'][k], y[k])
        print(f'  {"all" if T is None else f"first {T:.0f} s":9s} n {k.sum()} ({k.sum() / res[lb]["tl"][k][-1]:.2f} Hz): stamp-to-receive mean {s2r[k].mean():.1f} p95 {np.percentile(s2r[k], 95):.1f} max {s2r[k].max():.1f} ms; latency_ms mean {pr[k].mean():.1f} p95 {np.percentile(pr[k], 95):.1f}; '
              f'x scan-to-scan {wx["s2s"]:.3f} mm, raw std {wx["raw"]:.3f}; 1 s MA std {wx["ma_std"]:.3f} (white {wx["white_ma"]:.3f}), peak {wx["peak"]:.2f}; y s2s {wy["s2s"]:.3f}, MA std {wy["ma_std"]:.3f}; estimate x std {xe[ke].std():.3f}')
    show(); show(60.0)
    print(f'  e-stop topic {set(m.data for _, m in d["/j100_0948/platform/emergency_stop"])}; wheels max |v| {np.abs(w).max():.2f} mm/s; cmd_vel messages {n["/j100_0948/platform/cmd_vel"]}; imu {len(ei)} msgs; estimate valid {100 * len(est) / len(d["/treadmill/estimate"]):.1f} %; x mean {x.mean():.2f}, y mean {y.mean():.2f} mm')
print('Lowest frequency a 63-75 s window resolves: bin 1/T = 0.016 / 0.013 Hz; 0.03 Hz is about 2 cycles of the off run. One run each, in order on then off, no repeat.')
fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
for lb, c in (('on', 'C0'), ('off', 'C3')):
    R = res[lb]
    ax[0].plot(R['tl'], R['x'] - R['x'].mean(), lw=0.4, color=c, alpha=0.4); ax[0].plot(R['tl'][9:], ma(R['x'], 10) - R['x'].mean(), lw=1.2, color=c, label=f'tracking {lb}, 1 s avg')
    ax[1].plot(R['tl'], R['s2r'], lw=0.5, color=c, label=f'tracking {lb}')
ax[0].set_ylabel('lidar x - mean [mm]'); ax[0].legend(fontsize=8); ax[1].set_ylabel('stamp to receive [ms]'); ax[1].set_xlabel('s from first pose'); ax[1].legend(fontsize=8)
fig.tight_layout(); fig.savefig(f'{FIG}/zed_ab.png', dpi=110)
