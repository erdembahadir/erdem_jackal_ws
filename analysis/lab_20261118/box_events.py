#!/usr/bin/env python3
"""Item 4: impacts of the 25 mm box runs, 18 Nov (3 runs, all faulted) against the 13 Nov box runs. Impact = first gyro spike (>80 mrad/s) of a cluster; baseline = 1.5-6 s before.
Per impact: baseline y / yaw (EKF), first excursion (min y 0-1.5 s), rebound (max y 0.5-4 s), yaw swing, lidar-pose latency at the impact, barrier / fault events."""
import sys, csv, numpy as np
sys.path.insert(0, '../lateral'); sys.path.insert(0, '../robot_bringup')
import lat_common as L, quicklook as q
RUNS = ['box25_pidslow08_r1', 'box25_pidslow10_r1', 'box25_adrc_r5', 'box25_adrc_r2', 'box25_pid_r2', 'box25_smc_r2', 'box25_adrc_r3', 'box25_pid_r3', 'box25_pidslow_r1', 'box25_pidslow_r2', 'box25_pid_r4', 'box25_smc_r3', 'box25_adrc_r4', 'box25_smc_r4']
rows = []
for lab in RUNS:
    try:
        R = L.load(lab)
    except Exception as e:
        print(lab, 'skip', e); continue
    d, _, t0, _ = q.read(R['path']); es = R['est']; g = R['gyro']; lid = R['lid']
    lp = d['/treadmill/lidar_pose']; tl = np.array([t - t0 for t, _ in lp]); lat = np.array([m.latency_ms for _, m in lp]); age = np.array([(t - (m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec)) for t, m in lp]) * 1e3
    b0, b1 = R['belt']
    k = (np.abs(g[:, 1]) > 0.08) & (g[:, 0] > b0 + 8)
    ts = g[k, 0]; imp = []
    for t in ts:
        if not imp or t - imp[-1] > 4.0: imp.append(t)
    sev = [(round(a, 1), b) for a, b in R['sev']]
    for n, t in enumerate(imp):
        b = (es[:, 0] >= t - 6) & (es[:, 0] <= t - 1.5); yb = 1e3 * np.median(es[b, 2]); yawb = np.degrees(np.median(es[b, 3]))
        e1 = (es[:, 0] >= t) & (es[:, 0] <= t + 1.5); e2 = (es[:, 0] >= t + 0.5) & (es[:, 0] <= t + 4.0)
        ymin = 1e3 * es[e1, 2].min(); ymax = 1e3 * es[e2, 2].max(); yawmax = np.degrees(es[e1, 3].max()) - yawb; yawmin = np.degrees(es[e2, 3].min()) - yawb
        # lidar pose step at the impact (largest |dy| between consecutive valid poses within 0 .. 1.5 s)
        kl = (lid[:, 0] >= t - 0.3) & (lid[:, 0] <= t + 1.5); dy = np.abs(np.diff(1e3 * lid[kl, 2])).max() if kl.sum() > 2 else np.nan
        kk = (tl >= t - 1) & (tl <= t + 3); lat_i = np.median(lat[kk]) if kk.any() else np.nan
        flt = [e for e in sev if t - 1 <= e[0] <= t + 12]
        rows.append(dict(run=lab, n=n + 1, t=t, y_base=yb, yaw_base=yawb, y_min=ymin, y_max=ymax, dy_min=ymin - yb, dy_max=ymax - yb, yaw_up=yawmax, yaw_dn=yawmin, lid_step=dy, lat_ms=lat_i,
                         lat_run_p95=np.percentile(lat, 95), age_med=np.median(age), events=';'.join(f'{a}:{b}' for a, b in flt)))
        r = rows[-1]
        print(f"{lab:20s} #{n+1} t {t:6.1f} base y {yb:+6.1f} yaw {yawb:+.2f} | min {ymin:+6.1f} ({ymin-yb:+6.1f}) max {ymax:+6.1f} ({ymax-yb:+6.1f}) | yaw +{yawmax:.2f}/{yawmin:+.2f} deg | lidar step {dy:5.1f} mm | lat {lat_i:5.1f} (run p95 {r['lat_run_p95']:.0f}) ms | {r['events']}")
with open('data/box_events.csv', 'w') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); [w.writerow({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()}) for r in rows]
