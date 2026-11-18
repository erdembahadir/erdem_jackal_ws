#!/usr/bin/env python3
"""Item 3: cloud stamp convention and sweep duration from the raw Hesai clouds in the bags that contain them (the 18 Nov bags do not record the scan topic):
header stamp vs per-point 'timestamp' (float64, absolute), bag receive time, 1st / last point, and the horizontal azimuth at the first / last point (where the sweep starts / ends).
usage: scan_stamps.py BAG [n_msgs]   -> scan_stamps.csv (appended per bag)"""
import csv, os, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
bag = os.path.expanduser(sys.argv[1]); N = int(sys.argv[2]) if len(sys.argv) > 2 else 60
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
topic = [t.name for t in r.get_all_topics_and_types() if t.name.endswith('lidar3d_0/points')][0]; r.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
rows = []; n = 0; skip = 20
while r.has_next() and n < N + skip:
    tp, data, t = r.read_next(); n += 1
    if n <= skip: continue
    m = deserialize_message(data, PointCloud2); f = {x.name: x for x in m.fields}
    dt = np.dtype({'names': list(f), 'formats': [{7: '<f4', 8: '<f8', 4: '<u2', 2: 'u1'}.get(f[k].datatype, '<f4') for k in f], 'offsets': [f[k].offset for k in f], 'itemsize': m.point_step})
    P = np.frombuffer(bytes(m.data), dtype=dt); ok = np.isfinite(P['x']); pt = P['timestamp'][ok].astype(float); st = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
    az = np.degrees(np.arctan2(P['y'][ok], P['x'][ok]))
    i0, i1 = np.argmin(pt), np.argmax(pt)
    rows.append(dict(stamp=st, rx_minus_stamp_ms=1e3 * (t * 1e-9 - st), first_pt_minus_stamp_ms=1e3 * (pt.min() - st), last_pt_minus_stamp_ms=1e3 * (pt.max() - st), mean_pt_minus_stamp_ms=1e3 * (pt.mean() - st), az_first=az[i0], az_last=az[i1], n=int(ok.sum())))
a = lambda k: np.array([x[k] for x in rows])
out = dict(bag=os.path.basename(bag.rstrip('/')), msgs=len(rows), **{k + '_med': round(float(np.median(a(k))), 2) for k in ('rx_minus_stamp_ms', 'first_pt_minus_stamp_ms', 'last_pt_minus_stamp_ms', 'mean_pt_minus_stamp_ms', 'az_first', 'az_last')},
           sweep_ms_med=round(float(np.median(a('last_pt_minus_stamp_ms') - a('first_pt_minus_stamp_ms'))), 2), rx_minus_last_pt_ms=round(float(np.median(a('rx_minus_stamp_ms') - a('last_pt_minus_stamp_ms'))), 2))
print(out)
new = not os.path.exists('scan_stamps.csv')
with open('scan_stamps.csv', 'a', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(out)); (w.writeheader() if new else None); w.writerow(out)
