import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import drops


def test_imu_events_and_metrics():
    rng = np.random.default_rng(0)
    t = np.arange(0, 60, 0.015)
    az = 9.8 + 0.1 * rng.standard_normal(len(t))
    for te in (20.0, 35.0):
        k = (t >= te) & (t < te + 0.3)
        az[k] += 5 * np.sin(2 * np.pi * (t[k] - te) / 0.15)
    ev = drops.imu_events(t, az)
    assert len(ev) == 2 and abs(ev[0][0] - 20.0) < 0.5 and abs(ev[1][0] - 35.0) < 0.5
    tp = np.arange(0, 60, 0.1)
    x = np.zeros_like(tp); y = np.zeros_like(tp); yaw = np.zeros_like(tp)
    for te, a in ((20.0, 50.0), (35.0, -3.0)):
        k = tp >= te
        x[k] += a * np.exp(-(tp[k] - te) / 2.0)
    r = drops.drop_metrics(tp, x, y, yaw, [20.0, 35.0], [38.0], ['side_left'])
    assert abs(r[0]['peak'][0] - 50) < 5 and r[0]['recovery_s'] is not None and 4 < r[0]['recovery_s'] < 8
    assert r[1]['recovery_s'] == 0.0 and r[1]['barrier'] == ['side_left'] and r[0]['barrier'] == []
    assert drops.impacts_from_marks([18.0], [20.0, 35.0]) == [(20.0, True)]
    assert 'YES' in '\n'.join(drops.format_rows(r))
