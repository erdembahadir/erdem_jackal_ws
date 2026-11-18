import sys, csv, numpy as np
sys.path.insert(0, '../lateral')
import lat_common as L
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
R = L.load('cal_static3'); t0 = R['t0']; lid = R['lid']
fig, ax = plt.subplots(3, 1, figsize=(14, 9), sharex=True)
for name, c in (('cal_static3_oakd', 'k'),):
    r = list(csv.DictReader(open(f'data/{name}_tagcam.csv')))
    t = np.array([float(x['t_wall_s']) for x in r]) - 0.015 - t0
    p = np.array([[float(x[f't0_t{a}_m']) for a in 'xyz'] for x in r])
    for i in range(3): ax[i].plot(t, 1e3 * p[:, i], '.', ms=1, color=c)
ax[0].plot(lid[:, 0], 1e3 * lid[:, 1], 'r.-', ms=3, lw=.5); ax[1].plot(lid[:, 0], 1e3 * lid[:, 2], 'r.-', ms=3, lw=.5)
for e in R['sev']: ax[0].axvline(e[0], color='b')
print(R['sev'])
ax[0].set_ylabel('lidar x (red) / cam tx mm'); ax[1].set_ylabel('lidar y / cam ty'); ax[2].set_ylabel('cam tz')
plt.savefig('/tmp/claude-1000/-home-erdem/ca845061-cbbf-4912-8c70-46f4405380ec/scratchpad/cal3.png', dpi=70)
print(lid[0,0], lid[-1,0], t0)
