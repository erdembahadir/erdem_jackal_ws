"""G2c (clean run with the A-C fixes) vs G2 steady 0.278: oscillation, errors, estimate quality, commands, mode stability.
Run load_g2.py on both bags first (g2.npz, g2c.npz).  Writes g2c_vs_g2.md and g2c_vs_g2.png."""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

SP = 0.03


def seg(d, a, b):
    T0 = d['est'][0, 0]
    G, L, E, I = d['dbg'], d['lidar'], d['est'], d['imu']
    g = (G[:, 0]-T0 >= a) & (G[:, 0]-T0 < b); l = (L[:, 0]-T0 >= a) & (L[:, 0]-T0 < b)
    e = (E[:, 0]-T0 >= a) & (E[:, 0]-T0 < b); i = (I[:, 0]-T0 >= a) & (I[:, 0]-T0 < b)
    lx = L[l, 1] - SP; ly = L[l, 2]; lyaw = np.degrees(L[l, 3])
    # estimate x vs lidar x at the lidar times (pose stamp ~ receive - 0.155 s; the estimate refers to the EKF's time line)
    ex_at = np.interp(L[l, 0], G[g, 0], G[g, 1])
    # spectrum of lidar x (10 Hz) and band power 1-2.5 Hz
    x = lx - lx.mean(); n = len(x); f = np.fft.rfftfreq(n, 0.1); P = np.abs(np.fft.rfft(x * np.hanning(n)))
    band = (f > 1.0) & (f < 2.5)
    k = np.argmax(P[band]); f_pk = f[band][k]
    amp_band = np.sqrt(np.sum(P[band] ** 2)) * 2 / np.sum(np.hanning(n))       # ~ amplitude in the band [m]
    mode = G[g, 17]; switches = int(np.sum(np.diff(mode) != 0))
    # belt speed from wheels - lidar dx/dt (10 Hz windows)
    w = np.where(l)[0]; vg = np.diff(L[w, 1]) / np.diff(L[w, 0])
    vw = np.array([E[(E[:, 0] >= L[p, 0]) & (E[:, 0] < L[q, 0]), 8].mean() for p, q in zip(w[:-1], w[1:])])
    return dict(
        dur=b - a, x_rms=1e3*np.sqrt(np.mean(lx**2)), x_std=1e3*lx.std(), x_pk=1e3*lx[np.argmax(np.abs(lx))], x_mean=1e3*lx.mean(),
        y_rms=1e3*np.sqrt(np.mean(ly**2)), y_pk=1e3*ly[np.argmax(np.abs(ly))], yaw_rms=np.sqrt(np.mean(lyaw**2)), yaw_pk=lyaw[np.argmax(np.abs(lyaw))],
        est_x_std=1e3*G[g, 1].std(), est_vs_lidar=1e3*np.sqrt(np.mean((ex_at - lx)**2)),
        vb_mean=G[g, 4].mean(), vb_std=G[g, 4].std(), vb_true=np.nanmean(vw - vg),
        v_std=G[g, 5].std(), v_rng=(G[g, 5].min(), G[g, 5].max()), w_std=G[g, 6].std(), wheel_std=E[e, 8].std(),
        imu_std=I[i, 2].std(), f_pk=f_pk, band_amp=1e3*amp_band, run=100*np.mean(mode == 0), switches=switches,
        sat=100*G[g, 12].mean(), valid=100*G[g, 14].mean(), spec=(f, P / np.sum(np.hanning(n)) * 2))


g2, g2c = np.load('g2.npz'), np.load('g2c.npz')
A = seg(g2, 100, 124)             # G2 steady 0.278 (before the fixes)
B = seg(g2c, 40, 90)              # G2c steady 1.0 km/h (with the fixes)
C = seg(g2c, 10, 23)              # G2c engaged, belt 0
rows = [('duration [s]', 'dur', '{:.0f}'), ('x err RMS / std [mm] (lidar)', ('x_rms', 'x_std'), '{:.1f} / {:.1f}'), ('x err mean [mm]', 'x_mean', '{:+.1f}'),
        ('x err peak [mm]', 'x_pk', '{:+.1f}'),
        ('1-2.5 Hz band amplitude of x [mm]', 'band_amp', '{:.2f}'), ('peak frequency in 1-2.5 Hz [Hz]', 'f_pk', '{:.2f}'),
        ('y RMS / peak [mm]', ('y_rms', 'y_pk'), '{:.1f} / {:+.1f}'), ('yaw RMS / peak [deg]', ('yaw_rms', 'yaw_pk'), '{:.2f} / {:+.2f}'),
        ('estimate x std [mm]', 'est_x_std', '{:.1f}'), ('estimate vs lidar x RMS [mm]', 'est_vs_lidar', '{:.1f}'),
        ('vb_hat mean / std [m/s]', ('vb_mean', 'vb_std'), '{:.3f} / {:.4f}'), ('belt from wheels - lidar [m/s]', 'vb_true', '{:.3f}'),
        ('v_cmd std [m/s]', 'v_std', '{:.4f}'), ('w_cmd std [rad/s]', 'w_std', '{:.4f}'), ('wheel speed std [m/s]', 'wheel_std', '{:.4f}'),
        ('IMU acc x std [m/s^2]', 'imu_std', '{:.3f}'), ('controller mode run [%]', 'run', '{:.0f}'), ('mode switches', 'switches', '{:d}'),
        ('v saturated [%]', 'sat', '{:.0f}'), ('estimate valid [%]', 'valid', '{:.0f}')]
with open('g2c_vs_g2.md', 'w') as fh:
    fh.write('| | G2 steady 0.278 (100-124 s), before | **G2c steady 1.0 km/h (40-90 s), after** | G2c engaged, belt 0 (10-23 s) |\n|---|---|---|---|\n')
    for name, k, fmt in rows:
        cells = []
        for S in (A, B, C):
            v = tuple(S[x] for x in k) if isinstance(k, tuple) else (S[k],)
            cells.append(fmt.format(*v))
        fh.write(f'| {name} | ' + ' | '.join(cells) + ' |\n')
print(open('g2c_vs_g2.md').read())
# plot: lidar x time series (same length) + spectra
fig, ax = plt.subplots(2, 1, figsize=(12, 8))
for d, a, lab in ((g2, 100, 'G2 0.278 m/s, before'), (g2c, 40, 'G2c 1.0 km/h, after')):
    T0 = d['est'][0, 0]; L = d['lidar']; t = L[:, 0] - T0; w = (t >= a) & (t < a + 20)
    ax[0].plot(t[w] - a, 1e3 * (L[w, 1] - SP), lw=0.8, label=lab)
ax[0].set_xlabel('s'); ax[0].set_ylabel('x err (lidar) [mm]'); ax[0].legend(); ax[0].set_title('20 s of steady belt, x error from the lidar pose')
for S, lab in ((A, 'G2 before'), (B, 'G2c after')):
    f, P = S['spec']; ax[1].semilogy(f, 1e3 * P, label=lab)
ax[1].axvline(1.67, color='r', ls=':', label='1.67 Hz'); ax[1].set_xlabel('Hz'); ax[1].set_ylabel('x amplitude [mm]'); ax[1].legend(); ax[1].set_xlim(0, 5)
fig.tight_layout(); fig.savefig('g2c_vs_g2.png', dpi=110)
