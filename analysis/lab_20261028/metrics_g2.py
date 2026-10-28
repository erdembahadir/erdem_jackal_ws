"""Per-segment metrics of G2 -> g2_segments.md (run load_g2.py and plots_g2.py first)."""
import numpy as np
from plots_g2 import SEG, d, T0, E, G, L, B, et, gt, lt, bt, SP
vbt = np.load('vb_true.npy')
rows = []
def ftms_at(t): return B[max(0, np.searchsorted(bt, t)-1), 1]
for a, b, name in SEG:
    g = (gt >= a) & (gt < b); l = (lt >= a) & (lt < b); v = (vbt[:, 0] >= a) & (vbt[:, 0] < b)
    exl = 1e3*(L[l, 1]-SP); eyl = 1e3*L[l, 2]; eyaw = np.degrees(L[l, 3])
    exe = 1e3*G[g, 1]
    # settling: first time after which |lidar x err| stays < 20 mm (only for transient segments)
    st = ''
    if any(k in name for k in ('->', 'pull', 'push', 'start')):
        bad = np.where(np.abs(exl) >= 20)[0]
        st = '%.1f' % (lt[l][bad[-1]+1]-a) if len(bad) and bad[-1]+1 < l.sum() else ('never' if len(bad) else '0')
    ftms = np.array([ftms_at(t) for t in gt[g]])
    vbh = G[g, 4]
    vb_smooth = np.convolve(vbh, np.ones(50)/50, 'same')
    rows.append(dict(seg=name, t=f'{a:.0f}-{b:.0f}',
        x=f'{exl[np.argmax(np.abs(exl))]:+.0f} / {np.sqrt(np.mean(exl**2)):.0f}', xe=f'{exe[np.argmax(np.abs(exe))]:+.0f} / {np.sqrt(np.mean(exe**2)):.0f}',
        y=f'{eyl[np.argmax(np.abs(eyl))]:+.0f} / {np.sqrt(np.mean(eyl**2)):.1f}', yaw=f'{eyaw[np.argmax(np.abs(eyaw))]:+.1f} / {np.sqrt(np.mean(eyaw**2)):.2f}',
        settle=st, vb=f'{np.mean(vbh-ftms):+.3f} / {np.std(vbh):.3f}', vbt=f'{np.mean(vbt[v, 1]):.3f}',
        v=f'{G[g, 5].min():.2f}..{G[g, 5].max():.2f}', w=f'{np.abs(G[g, 6]).max():.3f}',
        sat=f'{100*G[g, 12].mean():.0f}', run=f'{100*np.mean(G[g, 17] == 0):.0f}', valid=f'{100*G[g, 14].mean():.0f}'))
hdr = ('segment', 't [s]', 'x err lidar peak / RMS [mm]', 'x err estimate peak / RMS [mm]', 'y lidar peak / RMS [mm]', 'yaw peak / RMS [deg]',
       'settle <20 mm [s]', 'vb_hat - FTMS mean / vb_hat std [m/s]', 'belt from wheels+lidar [m/s]', 'v_cmd [m/s]', '|w| max [rad/s]',
       'v sat %', 'mode run %', 'est valid %')
keys = ('seg', 't', 'x', 'xe', 'y', 'yaw', 'settle', 'vb', 'vbt', 'v', 'w', 'sat', 'run', 'valid')
with open('g2_segments.md', 'w') as f:
    f.write('| ' + ' | '.join(hdr) + ' |\n|' + '---|'*len(hdr) + '\n')
    for r in rows:
        f.write('| ' + ' | '.join(r[k] for k in keys) + ' |\n')
print(open('g2_segments.md').read())
# vb_hat lag after FTMS changes: time from FTMS change to vb_hat (1 s mean) reaching 63 % of the step
print('belt-speed estimate response to the FTMS changes (1 s moving mean of vb_hat):')
vbm = np.convolve(G[:, 4], np.ones(50)/50, 'same')
ch = [i for i in range(1, len(B)) if abs(B[i, 1]-B[i-1, 1]) > 0.01 and 90 < bt[i] < 180]
for i in ch:
    t1, v0, v1 = bt[i], B[i-1, 1], B[i, 1]
    tgt = v0 + 0.63*(v1-v0); w = (gt > t1-1) & (gt < t1+4)
    cross = gt[w][np.where((vbm[w]-tgt)*np.sign(v1-v0) >= 0)[0]]
    print(f'  FTMS {v0:.3f}->{v1:.3f} at {t1:.1f} s: vb_hat 63 % at {cross[0]-t1:+.2f} s' if len(cross) else f'  {t1:.1f}: none')
# actual belt deceleration on the two decreases from wheels+lidar, 1 s smoothing
for a, b in ((152.5, 156.5), (174.5, 178.5)):
    w = (vbt[:, 0] > a) & (vbt[:, 0] < b); s = np.convolve(vbt[:, 1], np.ones(100)/100, 'same')[w]; tt = vbt[w, 0]
    dv = np.gradient(s, tt)
    print(f'  decrease {a:.0f}-{b:.0f} s: belt (wheels - lidar, 1 s smoothing) {s.max():.2f} -> {s.min():.2f} m/s, steepest {dv.min():+.2f} m/s^2')
