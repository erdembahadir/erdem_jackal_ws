#!/usr/bin/env python3
"""Offline tag poses (camera frame) of tags 0 (robot) and 3 (treadmill reference) from an OAK-D video.mjpeg, same detector / PnP as record_oakd.py
(tagpose.worker_task, CORNER_REFINE_SUBPIX, IPPE_SQUARE + LM). Output data/<folder>_tagcam.csv: seq,t_wall_s, then per tag found, t (m), rvec (rad).
Usage: nice -n 19 python3 tagcam.py <oakd folder> [more folders]   (skips folders whose csv exists)."""
import csv
import json
import multiprocessing as mp
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'docs', 'ground_truth'))
sys.path.insert(0, os.path.expanduser('~/erdem_jackal_data/ground_truth'))
import tagpose  # noqa: E402
from oakd_jpeg_tools import offsets, open_video  # noqa: E402


def task(a):
    k, tw, jpg = a
    seq, _, out = tagpose.worker_task((k, tw, jpg))
    cv2 = tagpose._W['cv2']
    row = [k, tw]
    for tid in (0, 3):
        if tid in out:
            R, tv, _ = out[tid]
            rv = cv2.Rodrigues(np.array(R).reshape(3, 3))[0].ravel()
            row += [1, *tv, *rv]
        else:
            row += [0] + [float('nan')] * 6
    return row


def run(folder):
    name = os.path.basename(folder.rstrip('/'))
    out = os.path.join(HERE, 'data', name + '_tagcam.csv')
    if os.path.isfile(out):
        print('exists', out); return
    intr = json.load(open(os.path.join(folder, 'intrinsics.json')))
    fr = list(csv.DictReader(open(os.path.join(folder, 'frames.csv'))))
    f, m = open_video(os.path.join(folder, 'video.mjpeg')); off = offsets(m) + [len(m)]
    assert len(off) - 1 == len(fr), (len(off) - 1, len(fr))
    tasks = ((k, float(fr[k]['t_wall_s']), bytes(m[off[k]:off[k + 1]])) for k in range(len(fr)))
    with mp.Pool(3, initializer=tagpose.worker_init, initargs=(intr['K'], intr['dist'], 0.1, [0, 3], None)) as p, open(out + '.tmp', 'w') as o:
        w = csv.writer(o)
        w.writerow(['seq', 't_wall_s'] + [f't{t}_{c}' for t in (0, 3) for c in ('found', 'tx_m', 'ty_m', 'tz_m', 'rx_rad', 'ry_rad', 'rz_rad')])
        for row in p.imap(task, tasks, chunksize=16):
            w.writerow([row[0], f'{row[1]:.6f}'] + [(f'{v:.6f}' if isinstance(v, float) else v) for v in row[2:]])
    os.replace(out + '.tmp', out)
    print('done', name, len(fr), flush=True)


if __name__ == '__main__':
    for fo in sys.argv[1:]:
        run(fo)
