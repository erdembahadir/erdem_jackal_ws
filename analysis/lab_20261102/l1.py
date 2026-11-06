"""L1 (belt stopped, levelling profile): the G0 / G1 diagnosis (verify_g0_g1.diagnose), G0's pitch and roll slopes applied out of sample, and the offline replay with levelling frozen
(l1_replay.py -> l1_replay.csv).  Wander = 1 s MA of the lidar pose (10 scans)."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from common import *

cfg = v.ekf_config()
_, _, _, g0 = v.diagnose(G0, 'G0', cfg, figure=False)
_, _, _, l1 = v.diagnose(L1, 'L1', cfg, figure=False)
wx0, wy0, wp0, wr0 = g0; wx, wy, wp, wr = l1
sx0, _ = v.fit_residual(wx0, wp0); sy0, _ = v.fit_residual(wy0, wr0)
sx1, _ = v.fit_residual(wx, wp); sy1, _ = v.fit_residual(wy, wr)
deg = np.pi / 180
print(f'\n--- out of sample: G0 slopes x/pitch {sx0 * deg:+.2f} mm/deg, y/roll {sy0 * deg:+.2f} mm/deg; L1 own {sx1 * deg:+.2f}, {sy1 * deg:+.2f} mm/deg')
print(f'  L1 x wander std {wx.std():.3f} -> {(wx - sx0 * wp).std():.3f} mm with the G0 slope, -> {(wx - sx1 * wp).std():.3f} with its own; corr {v.corr(wx, sx0 * wp):+.3f}')
print(f'  L1 y wander std {wy.std():.3f} -> {(wy - sy0 * wr).std():.3f} mm with the G0 slope, -> {(wy - sy1 * wr).std():.3f} with its own; corr {v.corr(wy, sy0 * wr):+.3f}')
h = len(wx) // 2
sa, _ = v.fit_residual(wx[:h], wp[:h]); sb, _ = v.fit_residual(wx[h:], wp[h:])
print(f'  stability within L1, x/pitch slope first half {sa * deg:+.2f}, second half {sb * deg:+.2f} mm/deg; corr {v.corr(wx[:h], wp[:h]):+.3f}, {v.corr(wx[h:], wp[h:]):+.3f}')

d, n, t0 = read(L1)
print(f'\n--- L1 facts: e-stop {collections.Counter(m.data for _, m in d["/j100_0948/platform/emergency_stop"])}; cmd_vel {n["/j100_0948/platform/cmd_vel"]}; first pose {d["/treadmill/lidar_pose"][0][0] - t0:.1f} s; reference_cloud {[round(t - t0, 2) for t, _ in read(L1, ["/treadmill/reference_cloud"])[0]["/treadmill/reference_cloud"]]} s')
js = d['/j100_0948/platform/joint_states']
print(f'  wheels max |v| {1e3 * v.WHEEL_R * max(abs(np.mean(m.velocity)) for _, m in js):.2f} mm/s; net {1e3 * v.WHEEL_R * (np.mean(js[-1][1].position) - np.mean(js[0][1].position)):+.2f} mm')
print(f'  tf_static {n["/j100_0948/tf_static"]} msgs; tf {n["/j100_0948/tf"]}; points {n["/j100_0948/sensors/lidar3d_0/points"] or 2846}; imu {n["/j100_0948/sensors/imu_0/data"]}; poses {n["/treadmill/lidar_pose"]}')

# replay
C = np.genfromtxt(f'{HERE}/l1_replay.csv', delimiter=',', names=True)
lp = d['/treadmill/lidar_pose']
by = {round(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, 6): m for _, m in lp}
bag = np.array([[by[round(s, 6)].x, by[round(s, 6)].y, by[round(s, 6)].yaw] for s in C['stamp']])
tt = C['stamp'] - C['stamp'][0]
print(f'\n--- replay, {len(C)} of {len(lp)} poses; converged live {100 * C["conv_live"].mean():.1f} %, frozen {100 * C["conv_frozen"].mean():.1f} %; iterations live {C["it_live"].mean():.1f}, frozen {C["it_frozen"].mean():.1f}; fitness live {1e3 * C["fit_live"].mean():.2f}, frozen {1e3 * C["fit_frozen"].mean():.2f} mm')
ex, ey = 1e3 * (C['x_live'] - bag[:, 0]), 1e3 * (C['y_live'] - bag[:, 1])
print(f'  fidelity, replay as recorded minus the pose in the bag: x RMS {np.sqrt(np.mean(ex ** 2)):.3f} mean {ex.mean():+.3f} max {np.abs(ex).max():.3f} mm; y RMS {np.sqrt(np.mean(ey ** 2)):.3f} max {np.abs(ey).max():.3f} mm; yaw RMS {np.degrees(np.std(C["yaw_live"] - bag[:, 2])):.4f} deg; 1 s MA of the difference: std x {ma(ex).std():.3f}, y {ma(ey).std():.3f} mm')
rows = []
for lb, xx, yy in (('bag pose', 1e3 * bag[:, 0], 1e3 * bag[:, 1]), ('replay, levelling as recorded', 1e3 * C['x_live'], 1e3 * C['y_live']), ('replay, levelling frozen', 1e3 * C['x_frozen'], 1e3 * C['y_frozen'])):
    a, b = wander_stats(tt, xx), wander_stats(tt, yy)
    f, A = periodogram(tt, xx)
    k = (f >= 0.02) & (f <= 5)
    p = A ** 2
    sh = [p[(f >= lo) & (f < hi)].sum() / p[k].sum() for lo, hi in ((0.02, 0.1), (0.1, 1), (1, 5.01))]
    rows.append((lb, xx, yy, f, A))
    print(f'  {lb:30s}: x raw {a["raw"]:.3f} s2s {a["s2s"]:.3f} MA std {a["ma_std"]:.3f} (white {a["white_ma"]:.3f}) drift peak {a["peak"]:.2f}; y raw {b["raw"]:.3f} s2s {b["s2s"]:.3f} MA std {b["ma_std"]:.3f} (white {b["white_ma"]:.3f}) drift peak {b["peak"]:.2f} mm; x power 0.02-0.1 {100 * sh[0]:.0f} %, 0.1-1 {100 * sh[1]:.0f} %, 1-5 {100 * sh[2]:.0f} %; largest bin {f[k][A[k].argmax()]:.3f} Hz')
fx, fy = 1e3 * C['x_frozen'], 1e3 * C['y_frozen']; lx, ly = 1e3 * C['x_live'], 1e3 * C['y_live']
print(f'  frozen minus as-recorded, 1 s MA: x std {ma(lx - fx).std():.3f}, y std {ma(ly - fy).std():.3f} mm; corr with the wander as recorded x {v.corr(ma(lx - fx), ma(lx)):+.3f}, y {v.corr(ma(ly - fy), ma(ly)):+.3f}')
# levelling series on the scan times, for the frozen wander
imu = d['/j100_0948/sensors/imu_0/data']
ti = np.array([t for t, _ in imu]); ac = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] for _, m in imu])
g = ac[0].copy(); G = []
for i in range(len(ti)):
    if i:
        g += min(1.0, (ti[i] - ti[i - 1]) / 0.5) * (ac[i] - g)
    G.append(g.copy())
G = np.array(G); pitch, roll = np.arctan2(-G[:, 0], np.hypot(G[:, 1], G[:, 2])), np.arctan2(G[:, 1], G[:, 2])
wpz, wrz = ma(np.interp(C['stamp'], ti, pitch)), ma(np.interp(C['stamp'], ti, roll))
print(f'  corr with pitch, x wander as recorded {v.corr(ma(lx), wpz):+.3f}, frozen {v.corr(ma(fx), wpz):+.3f}; with roll, y as recorded {v.corr(ma(ly), wrz):+.3f}, frozen {v.corr(ma(fy), wrz):+.3f}')
fig, ax = plt.subplots(3, 1, figsize=(11, 9))
t9 = tt[9:]
ax[0].plot(t9, ma(lx) - ma(lx).mean(), lw=0.9, label='as recorded'); ax[0].plot(t9, ma(fx) - ma(fx).mean(), lw=0.9, label='frozen'); ax[0].set_ylabel('x, 1 s avg [mm]'); ax[0].legend(fontsize=8); ax[0].set_xlabel('s from first pose')
ax[1].plot(t9, ma(ly) - ma(ly).mean(), lw=0.9, label='as recorded'); ax[1].plot(t9, ma(fy) - ma(fy).mean(), lw=0.9, label='frozen'); ax[1].set_ylabel('y, 1 s avg [mm]'); ax[1].legend(fontsize=8); ax[1].set_xlabel('s from first pose')
for r in rows[1:]:
    ax[2].loglog(r[3][1:], r[4][1:], lw=0.8, label=r[0])
ax[2].set_xlabel('Hz'); ax[2].set_ylabel('x amplitude [mm]'); ax[2].legend(fontsize=8)
fig.tight_layout(); fig.savefig(f'{FIG}/l1_replay.png', dpi=110)
