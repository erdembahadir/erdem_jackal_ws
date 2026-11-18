#!/usr/bin/env python3
"""Item 3: lidar timing budget from the logs. Reads extract_runs.csv (per bag: lidar_pose receive - stamp, latency_ms, processing_ms, IMU / joint_states message age) and scan_stamps.csv
(raw clouds: stamp vs per-point timestamps), and sums the pieces on the wheel / IMU time line to compare with the EKF's lidar_time_offset 0.19 s and the refit 0.232 s.
Output: timing_budget.csv (per-component table), timing_budget_runs.csv (per-run medians), timing_budget.txt"""
import csv, numpy as np
R = [r for r in csv.DictReader(open('extract_runs.csv')) if r.get('age_med_ms')]
S = list(csv.DictReader(open('scan_stamps.csv')))
fl = lambda r, k: float(r[k])
txt = []; P = lambda s: (print(s), txt.append(s))
good = [r for r in R if r['label'] not in ('smoke_pid', 'smoke_smc', 'smoke_adrc') and float(r['n_lidar_pose']) > 300]
def agg(rows, k): v = np.array([fl(r, k) for r in rows]); return np.median(v), v.min(), v.max()
P('# Per-run medians of the lidar_pose message (bag receive on the robot - header stamp), localizer wall time, registration time; n runs = %d (runs with > 300 poses)' % len(good))
for day in ('2026-11-11', '2026-11-13', '2026-11-18'):
    g = [r for r in good if r['date'] == day]
    P(f"  {day}: n {len(g):2d} | age med {agg(g, 'age_med_ms')[0]:.1f} [{agg(g, 'age_med_ms')[1]:.1f}-{agg(g, 'age_med_ms')[2]:.1f}] ms, age p95 med {agg(g, 'age_p95_ms')[0]:.1f} | latency_ms med {agg(g, 'lat_med_ms')[0]:.1f} [{agg(g, 'lat_med_ms')[1]:.1f}-{agg(g, 'lat_med_ms')[2]:.1f}], p95 med {agg(g, 'lat_p95_ms')[0]:.1f} [{agg(g, 'lat_p95_ms')[1]:.1f}-{agg(g, 'lat_p95_ms')[2]:.1f}] | processing med {agg(g, 'proc_med_ms')[0]:.1f}, p95 med {agg(g, 'proc_p95_ms')[0]:.1f} | age - latency med {agg(g, 'age_minus_lat_med_ms')[0]:.1f} [{agg(g, 'age_minus_lat_med_ms')[1]:.1f}-{agg(g, 'age_minus_lat_med_ms')[2]:.1f}]")
d18 = [r for r in good if r['date'] == '2026-11-18' and r['label'].startswith('drift')]
age18 = agg(d18, 'age_med_ms')[0]; lat18 = agg(d18, 'lat_med_ms')[0]; proc18 = agg(d18, 'proc_med_ms')[0]; gap18 = agg(d18, 'age_minus_lat_med_ms')[0]
imu = np.median([fl(r, 'imu_age_med_ms') for r in good if r.get('imu_age_med_ms')]); jnt = np.median([fl(r, 'joint_age_med_ms') for r in good if r.get('joint_age_med_ms')])
sw = np.median([float(s['sweep_ms_med']) for s in S]); first = np.median([float(s['first_pt_minus_stamp_ms_med']) for s in S]); mid = np.median([float(s['mean_pt_minus_stamp_ms_med']) for s in S]); rxl = np.median([float(s['rx_minus_last_pt_ms']) for s in S])
P(f"\n# Raw clouds ({len(S)} bags with points: 26 Oct, 11 Nov; the 18 Nov bags do not record the scan topic): header stamp = first point (first point - stamp {first:+.1f} ms), sweep {sw:.1f} ms, mean point time stamp + {mid:.1f} ms, cloud receive - last point {rxl:.1f} ms (assembly / publish)")
for s in S: P('  ' + ', '.join(f'{k} {v}' for k, v in s.items()))
P(f"\n# Message ages: IMU {imu:.1f} ms, joint_states {jnt:.1f} ms (both host-stamped at arrival), lidar_pose {age18:.1f} ms (18 Nov drift runs); localizer latency_ms {lat18:.1f} ms, register_3dof {proc18:.1f} ms, age - latency {gap18:.1f} ms (= sweep {sw:.0f} ms + cloud transfer / conversion before on_scan)")
MCU = 80.0
rows = []
def add(name, v, note): rows.append((name, round(v, 1), note)); P(f'  {name:72s} {v:7.1f} ms  {note}')
P('\n# Budget on the wheel / IMU time line (what lidar_time_offset has to equal): pose describes the robot at (stamp + t_pose + lag_wheel) on the stamp line')
add('driver stamp: sweep start (first point = stamp)', first, 'verified on raw clouds')
add('registration reference time: mid sweep (mean point time, no deskew)', mid, 'localizer registers the whole 100 ms sweep rigidly; reads x y z only')
P('  (stamp vs firing: stamps and per-point times are host receive times (use_timestamp_type 1), so the packet / network delay cannot be read from the bags; it makes the stamp 1-5 ms later than the firing, i.e. lowers the sum by <= 5 ms; taken as 0)')
add('wheel / IMU data lag behind the physical motion (MCU reporting delay)', MCU, 'ASSUMED = 26 Oct sine-sweep T; NOT measured separately (params_robot sens.mcu_delay)')
b_mid = mid + MCU; b_end = sw + MCU; b_start = first + MCU
add('SUM, mid-sweep reference (stamp = firing assumed; <= 5 ms lower otherwise)', b_mid, 'compare 190 compensated, 232 refit')
add('SUM, end-of-sweep reference (if the pose were end-referenced)', b_end, '')
add('compensated lidar_time_offset (EKF)', 190.0, 'estimator_robot.yaml; G2 cross-correlation 28 Oct')
add('refit (8 runs, run medians)', 232.0, 'review_checks_20261118.md: mean 0.232, sd 0.017, range 0.215-0.255')
add('gap: compensated - mid-sweep sum', 190.0 - b_mid, '= wheel lag would have to be %.0f ms (not 80) if the lidar side is as listed' % (MCU + 190.0 - b_mid))
add('gap: refit - mid-sweep sum', 232.0 - b_mid, '= wheel lag %.0f ms' % (MCU + 232.0 - b_mid))
P('\n# Not part of the alignment offset (delays after the stamp that only decide when the EKF can use the pose)')
add('lidar_pose age (receive - stamp)', age18, 'sweep 100 + transfer %.0f + localizer %.0f' % (gap18 - sw, lat18))
add('  of which sweep', sw, '')
add('  of which cloud assembly / transfer before on_scan (age - latency - sweep)', gap18 - sw, 'cloud receive - last point 2-5 ms')
add('  of which localizer wall time (latency_ms median)', lat18, 'p95 %.0f ms; register_3dof median %.1f ms' % (agg(d18, 'lat_p95_ms')[0], proc18))
add('EKF: pose is applied at stamp + 190, i.e. waits for the wheel state', 190.0 - age18, 'applied %.0f ms after arrival (pending queue); with 232: %.0f ms' % (190 - age18, 232 - age18))
add('EKF: fused information age at the control cycle (stamp + 190 on the wheel line)', 190.0, 'the correction is current to the wheel line at that time')
with open('timing_budget.csv', 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['component', 'ms', 'note']); w.writerows(rows)
with open('timing_budget_runs.csv', 'w', newline='') as f:
    keys = ['date', 'time_utc', 'label', 'n_lidar_pose', 'age_med_ms', 'age_p95_ms', 'lat_med_ms', 'lat_p95_ms', 'proc_med_ms', 'proc_p95_ms', 'age_minus_lat_med_ms', 'stamp_interval_ms', 'imu_age_med_ms', 'joint_age_med_ms']
    w = csv.writer(f); w.writerow(keys); [w.writerow([r.get(k, '') for k in keys]) for r in good]
open('timing_budget.txt', 'w').write('\n'.join(txt) + '\n')
