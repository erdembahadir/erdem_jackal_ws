"""Latency definitions recomputed on G0, G2c, G2c_rep, G2c_rep2 (read-only, bags).  Windows: all poses; engaged and steady where the run has them.
  A latency_ms    LidarPose.latency_ms: lidar_localizer on_scan entry -> just before publishing the pose, std::chrono on the robot; the node's own number
  B processing_ms LidarPose.processing_ms: register_3dof call only, same clock
  C stamp->pose   bag receive of /treadmill/lidar_pose - its header stamp (= the cloud's header stamp): recorder on the robot, system clock
  D C - A         stamp -> entry of on_scan + transport to the recorder
Bag receive times are written by the recorder on the robot, so B and C include recording load only as scheduling."""
import sys
sys.path.insert(0, 'lab_20261102')
from common import *

runs = (('G0', G0, None), ('G2c', G2C, (40, 90)), ('G2c_rep', REP, (120, 277)), ('G2c_rep2', REP2, (61, 166)))
rows = {}
for lb, name, st in runs:
    d, n, t0 = read(name, ['/treadmill/lidar_pose', '/treadmill/control_debug'])
    lp = d['/treadmill/lidar_pose']
    t = np.array([x - t0 for x, _ in lp])
    A = np.array([m.latency_ms for _, m in lp]); B = np.array([m.processing_ms for _, m in lp])
    C = np.array([1e3 * (x - (m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec)) for x, m in lp])
    db = [x - t0 for x, m in d['/treadmill/control_debug'] if m.mode != 'disengaged']
    win = {'all': np.ones_like(t, bool)}
    if db:
        win['engaged'] = (t >= db[0]) & (t <= db[-1])
        win['not engaged'] = ~win['engaged']
    if st:
        win['steady'] = (t >= st[0]) & (t <= st[1])
    for w, k in win.items():
        if k.sum() < 10:
            continue
        f = lambda v: f'{np.median(v[k]):.1f} / {np.mean(v[k]):.1f} / {np.percentile(v[k], 95):.1f} / {v[k].max():.1f}'
        rows[(lb, w)] = (k.sum(), f(A), f(B), f(C), f(C - A))
    print(lb, 'max latency_ms time', round(t[A.argmax()], 1), 'first 60 s p95', round(np.percentile(A[t < t[0] + 60], 95), 1), 'n > 60 ms', int((A > 60).sum()))
print('| run | window | n | A latency_ms | B processing_ms | C stamp to bag receive | C - A |\n|---|---|---:|---|---|---|---|')
for (lb, w), r in rows.items():
    print(f'| {lb} | {w} | {r[0]} | {r[1]} | {r[2]} | {r[3]} | {r[4]} |')
print('(cells: median / mean / p95 / max, ms)')
