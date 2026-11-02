"""G2c_rep2 lateral bursts: times, duration and what coincides.  Burst = |y| > 6 mm or |yaw| > 0.6 deg (lidar), merged when closer than 3 s; steady belt only (61-166 s)."""
import sys
sys.path.insert(0, 'lab_20261102')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from common import *

for lb, name, A, B in (('G2c_rep2', REP2, 61, 166), ('G2c_rep', REP, 120, 277), ('G2c', G2C, 40, 90)):
    d, n, t0 = read(name)
    lp = d['/treadmill/lidar_pose']; tl = np.array([t - t0 for t, _ in lp])
    y, yaw, x = 1e3 * np.array([m.y for _, m in lp]), np.degrees([m.yaw for _, m in lp]), 1e3 * (np.array([m.x for _, m in lp]) - v.SP)
    fit, inl, ns, val = (np.array([float(getattr(m, c)) for _, m in lp]) for c in ('fitness', 'inlier_ratio', 'num_source', 'valid'))
    db = d['/treadmill/control_debug']; td = np.array([t - t0 for t, _ in db])
    wc, vb, ey, eyaw = np.array([m.w_cmd for _, m in db]), 1e3 * np.array([m.v_b_hat for _, m in db]), 1e3 * np.array([m.ey for _, m in db]), np.degrees([m.eyaw for _, m in db])
    pyw, py, reen, satw, mode = np.array([m.p_yaw for _, m in db]), np.array([m.p_y for _, m in db]), np.array([m.reentry for _, m in db]), np.array([m.sat_w for _, m in db]), np.array([m.mode for _, m in db])
    js = d['/j100_0948/platform/joint_states']; tj = np.array([t - t0 for t, _ in js]); V = np.array([m.velocity for _, m in js]) * v.WHEEL_R * 1e3
    wd = V[:, 1] - V[:, 0]; wm = V[:, :2].mean(axis=1)     # right - left, mm/s
    imu = d['/j100_0948/sensors/imu_0/data']; ti = np.array([t - t0 for t, _ in imu]); gz = np.array([m.angular_velocity.z for _, m in imu])
    sup = d['/treadmill/supervisor_status']; tsu = np.array([t - t0 for t, _ in sup]); ssu = np.array([m.data.split(',')[0] for _, m in sup])
    st = d['/treadmill/state']; tf = np.array([t - t0 for t, _ in st]); sp = np.array([m.speed for _, m in st]) if st else np.array([])
    rej = [(round(t - t0, 2), m.data[:60]) for t, m in d['/treadmill/lidar_rejects']]
    k = (tl >= A) & (tl <= B)
    print(f'\n===== {lb}, steady {A}-{B} s: y std {y[k].std():.2f} peak {y[k][np.argmax(np.abs(y[k]))]:+.1f} mm; yaw std {yaw[k].std():.3f} peak {yaw[k][np.argmax(np.abs(yaw[k]))]:+.2f} deg; rejects {rej}; supervisor {collections.Counter(ssu[(tsu >= A) & (tsu <= B)]).most_common(3)}; poses invalid {int((val[k] == 0).sum())}')
    kd = (td >= A) & (td <= B); kj = (tj >= A) & (tj <= B); ki = (ti >= A) & (ti <= B)
    print(f' mode {collections.Counter(mode[kd])}, sat_w {satw[kd].sum()}, reentry {reen[kd].sum()}; baseline: fitness {1e3 * fit[k].mean():.2f} +- {1e3 * fit[k].std():.2f} mm, inlier {inl[k].mean():.3f} +- {inl[k].std():.3f}, source {ns[k].mean():.0f} +- {ns[k].std():.0f}; wheel R-L std {wd[kj].std():.1f} mm/s, w_cmd std {wc[kd].std():.4f} rad/s, gyro std {gz[ki].std():.4f} rad/s, vb {vb[kd].mean():.1f} +- {vb[kd].std():.1f} mm/s')
    if len(sp):
        print(' FTMS in the window', collections.Counter(np.round(sp[(tf >= A) & (tf <= B)], 3)))
    # is the lateral motion real?  yaw from the gyro and from the wheels against the lidar yaw
    a_ = np.polyfit(np.interp(ti[ki], tj, wd), gz[ki], 1)[0]
    print(f' gyro on wheel R-L regression {1e3 * a_:.3f} rad/s per m/s = effective track {1e-3 / a_:.3f} m; corr {v.corr(np.interp(ti[ki], tj, wd), gz[ki]):+.3f}')
    b_g = gz[ki].mean()
    ig = np.cumsum((gz[ki] - b_g) * np.gradient(ti[ki]))
    yi = np.interp(ti[ki], tl, yaw)
    hp = lambda s, dt=0.02, T=30.0: s - np.convolve(s, np.ones(int(T / dt)) / int(T / dt), 'same')
    print(f' lidar yaw vs integrated gyro (minus mean gyro, both with a 30 s high-pass): corr {v.corr(hp(np.degrees(ig))[1000:-1000], hp(yi)[1000:-1000]):+.3f}, RMS lidar {hp(yi)[1000:-1000].std():.3f}, gyro {hp(np.degrees(ig))[1000:-1000].std():.3f} deg')
    # y kinematics: y' = v sin(yaw), so the integral of v_wheel sin(yaw) against the measured y; relative to the belt, the wheels drive across
    yd = np.gradient(y[k], tl[k]); pred = np.interp(tl[k], tj, wm) * np.radians(yaw[k])
    sm_ = lambda s: np.convolve(s, np.ones(10) / 10, 'same')
    print(f' dy/dt vs v_wheel * yaw (1 s avg): corr {v.corr(sm_(yd), sm_(pred)):+.3f}; RMS {sm_(yd).std():.2f} vs {sm_(pred).std():.2f} mm/s')
    f, Ay = periodogram(tl[k], y[k]); fy_, Ayw = periodogram(tl[k], yaw[k]); fw, Awd = periodogram(tj[kj], wd[kj])
    w_ = (f >= 0.02) & (f <= 2)
    print(f' spectrum: y largest {f[w_][Ay[w_].argmax()]:.3f} Hz {Ay[w_].max():.2f} mm; yaw largest {fy_[w_][Ayw[w_].argmax()]:.3f} Hz {Ayw[w_].max():.3f} deg')
    hit = ((np.abs(y) > 6) | (np.abs(yaw) > 0.6)) & k
    idx = np.flatnonzero(hit); groups = []
    for i in idx:
        if groups and tl[i] - tl[groups[-1][-1]] < 3.0:
            groups[-1].append(i)
        else:
            groups.append([i])
    print(f' bursts: {len(groups)}')
    print(' | start | end | dur | y peak | yaw peak | x peak | w_cmd peak | wheel R-L peak | gyro peak | fitness max (base) | source min | inlier min | vb range | supervisor | FTMS |')
    for g in groups:
        a, b = tl[g[0]], tl[g[-1]]
        kk = (tl >= a) & (tl <= b); dd = (td >= a) & (td <= b); jj = (tj >= a) & (tj <= b); ii = (ti >= a) & (ti <= b)
        pk = lambda s: s[np.argmax(np.abs(s))]
        ft = set(np.round(sp[(tf >= a - 1) & (tf <= b + 1)], 3)) if len(sp) else '-'
        print(f' | {a:.1f} | {b:.1f} | {b - a:.1f} | {pk(y[kk]):+.1f} | {pk(yaw[kk]):+.2f} | {pk(x[kk]):+.1f} | {pk(wc[dd]):+.3f} | {pk(wd[jj]):+.0f} | {pk(gz[ii]):+.3f} | {1e3 * fit[kk].max():.1f} ({1e3 * fit[k].mean():.1f}) | {ns[kk].min():.0f} | {inl[kk].min():.3f} | {vb[dd].min():.0f}..{vb[dd].max():.0f} | {set(ssu[(tsu >= a) & (tsu <= b)])} | {ft} |')
    # fractions inside bursts against outside
    inb = np.zeros_like(tl, bool)
    for g in groups:
        inb |= (tl >= tl[g[0]]) & (tl <= tl[g[-1]])
    if inb.any():
        print(f' inside / outside: fitness {1e3 * fit[inb].mean():.2f} / {1e3 * fit[k & ~inb].mean():.2f} mm; inlier {inl[inb].mean():.3f} / {inl[k & ~inb].mean():.3f}; source {ns[inb].mean():.0f} / {ns[k & ~inb].mean():.0f}; |x| RMS {np.sqrt(np.mean(x[inb] ** 2)):.2f} / {np.sqrt(np.mean(x[k & ~inb] ** 2)):.2f} mm')
        wb = np.interp(tj[kj], tl, inb.astype(float)) > 0.5
        print(f'   wheel R-L std {wd[kj][wb].std():.1f} / {wd[kj][~wb].std():.1f} mm/s; w_cmd std {wc[kd][np.interp(td[kd], tl, inb.astype(float)) > 0.5].std():.4f} / {wc[kd][np.interp(td[kd], tl, inb.astype(float)) < 0.5].std():.4f} rad/s')
    if lb == 'G2c_rep2':
        fig, ax = plt.subplots(5, 1, figsize=(12, 10), sharex=True)
        ax[0].plot(tl, y, lw=0.7); ax[0].set_ylabel('y [mm]')
        ax[1].plot(tl, yaw, lw=0.7); ax[1].set_ylabel('yaw [deg]')
        ax[2].plot(td, wc, lw=0.6, label='w_cmd'); ax[2].plot(ti, gz, lw=0.3, alpha=0.6, label='gyro'); ax[2].set_ylabel('rad/s'); ax[2].legend(fontsize=8)
        ax[3].plot(tj, np.convolve(wd, np.ones(25) / 25, 'same'), lw=0.6); ax[3].set_ylabel('wheel R-L, 0.5 s [mm/s]')
        ax[4].plot(tl, 1e3 * fit, lw=0.6); ax[4].set_ylabel('fitness [mm]'); ax[4].set_xlabel('s from bag start')
        for g in groups:
            for a_x in ax:
                a_x.axvspan(tl[g[0]], tl[g[-1]], color='0.85')
        ax[0].set_xlim(55, 172); fig.tight_layout(); fig.savefig('lab_20261103/figures/rep2_bursts.png', dpi=110)
