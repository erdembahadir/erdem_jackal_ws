import sys, csv, numpy as np
sys.path.insert(0, '../lateral')
import lat_common as L
OFF = -0.015          # robot - PC [s]
R = L.load('cal_static3'); t0 = R['t0']; lid = R['lid']
def load(name):
    r = list(csv.DictReader(open(f'data/{name}_tagcam.csv')))
    t = np.array([float(x['t_wall_s']) for x in r]) + OFF - t0
    P0 = np.array([[float(x[f't0_t{a}_m']) for a in 'xyz'] for x in r]) * 1e3
    P3 = np.array([[float(x[f't3_t{a}_m']) for a in 'xyz'] for x in r]) * 1e3
    return t, P0, P3
def plateaus(t, P, minlen=6.0, tol=2.0):
    ok = np.isfinite(P[:, 0]); out = []; i = 0; n = len(t)
    while i < n:
        if not ok[i]: i += 1; continue
        j = i; idx = [i]
        while j + 1 < n and (not ok[j + 1] or np.linalg.norm(P[j + 1] - np.median(P[idx[-60:]], 0)) < tol * 4):
            j += 1
            if ok[j]: idx.append(j)
        seg = np.array(idx)
        if t[seg[-1]] - t[seg[0]] >= minlen:
            out.append((t[seg[0]], t[seg[-1]]))
        i = j + 1
    return out
if __name__ == '__main__':
    for name in ('cal_static3_oakd.replaced_20261118_183506', 'cal_static3_oakd.replaced_20261118_183705', 'cal_static3_oakd'):
        t, P0, P3 = load(name); print('==', name, 'robot t', round(t[0], 1), round(t[-1], 1))
        print(' tag3 median cam (mm)', np.round(np.nanmedian(P3, 0), 1), 'tag0 found', np.isfinite(P0[:, 0]).mean().round(3))
        for a, b in plateaus(t, P0):
            k = (t >= a + 1) & (t <= b - 1); m = np.nanmedian(P0[k], 0); s = np.nanstd(P0[k], 0)
            kl = (lid[:, 0] >= a + 1 - 0.0) & (lid[:, 0] <= b - 1)
            ls = f'lidar n={kl.sum()} x {1e3*lid[kl,1].mean():.2f} y {1e3*lid[kl,2].mean():.2f} sd {1e3*lid[kl,1].std():.2f}/{1e3*lid[kl,2].std():.2f} yaw {np.degrees(lid[kl,3].mean()):.3f}' if kl.sum() > 3 else 'lidar none'
            print(f'  {a:7.1f}-{b:7.1f} ({b-a:5.1f}s) cam {np.round(m,1)} sd {np.round(s,2)} | {ls}')
