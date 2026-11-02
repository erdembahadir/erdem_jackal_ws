"""G1b_long: x / y wander, wheel stillness and spectrum, against G1b (28 Oct); is there a line near 0.128 Hz?  Uses verify_g0_g1.g1x and diagnose."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from common import *

cfg = v.ekf_config()
curves = {}
for name, label in ((G1B_LONG, 'G1b_long'), (G1B, 'G1b')):
    d, _ = v.g1x(name)
    v.diagnose(name, label, cfg, figure=False)
    t0 = 0
    act = [(t, m) for t, m in d['/treadmill/control_debug'] if m.mode != 'disengaged']
    a, b = act[0][0], act[-1][0]
    lp = [(t, m) for t, m in d['/treadmill/lidar_pose'] if a <= t <= b]
    tl = np.array([t for t, _ in lp]); xl = 1e3 * np.array([m.x for _, m in lp]); yl = 1e3 * np.array([m.y for _, m in lp])
    js = [(t, m) for t, m in d['/j100_0948/platform/joint_states'] if a <= t <= b]
    tj = np.array([t for t, _ in js]); w = 1e3 * v.WHEEL_R * np.array([np.mean(m.velocity) for _, m in js])
    tc = np.array([t for t, _ in act]); vc = 1e3 * np.array([m.v_cmd for _, m in act])
    T = tl[-1] - tl[0]
    print(f'\n--- {label}: window {T:.1f} s, bin width {1 / T:.4f} Hz, Hann main lobe about +-{2 / T:.3f} Hz')
    f, A = periodogram(tl, xl)
    fy, Ay = periodogram(tl, yl)
    fw, Aw = periodogram(tj, w)
    fc, Ac = periodogram(tc, vc)
    curves[label] = (f, A, fy, Ay, fw, Aw, T)
    for nm, ff, aa, u in (('lidar x', f, A, 'mm'), ('lidar y', fy, Ay, 'mm'), ('wheel speed', fw, Aw, 'mm/s'), ('v_cmd', fc, Ac, 'mm/s')):
        band = (ff >= 0.05) & (ff <= 0.5)
        idx = np.where(band)[0]
        top = idx[np.argsort(aa[idx])[::-1][:3]]
        near = (ff >= 0.128 - 2 / T) & (ff <= 0.128 + 2 / T)
        print(f'  {nm:11s}: top bins 0.05-0.5 Hz ' + ', '.join(f'{ff[i]:.3f} Hz {aa[i]:.3f}' for i in top) + f' {u}; largest within 0.128 +- {2 / T:.3f} Hz: {aa[near].max():.3f} at {ff[near][aa[near].argmax()]:.3f} Hz; median of the band {np.median(aa[idx]):.4f}')
    mov = np.abs(w) >= 1.0
    on = np.where(np.diff(mov.astype(int)) == 1)[0]
    ts = tj[on]; ts = ts[np.insert(np.diff(ts) > 1.0, 0, True)] if len(ts) else ts
    print(f'  wheel events (|v| >= 1 mm/s, merged within 1 s): {len(ts)}; intervals [s] {np.round(np.diff(ts), 1).tolist()}')
    print(f'  wheels still {100 * np.mean(~mov):.1f} %, exactly zero {100 * np.mean(w == 0):.1f} %')
fig, ax = plt.subplots(2, 1, figsize=(10, 7))
for lb, (f, A, fy, Ay, fw, Aw, T) in curves.items():
    ax[0].semilogy(f, A, lw=1, label=f'{lb} ({T:.0f} s)'); ax[1].semilogy(fw, Aw, lw=1, label=lb)
for a_, y in zip(ax, ('lidar x amplitude [mm]', 'wheel speed amplitude [mm/s]')):
    a_.axvline(0.128, color='k', ls=':', lw=0.8); a_.set_xlim(0, 1); a_.set_ylabel(y); a_.set_xlabel('Hz'); a_.legend(fontsize=8)
fig.tight_layout(); fig.savefig(f'{FIG}/g1b_long_spectrum.png', dpi=110)
