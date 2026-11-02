"""Shared helpers for the 2 Nov 2026 analyses: verify_g0_g1.py functions, with a topic filter on the reader (the L1 bag holds 9.5 GB of clouds)."""
import collections
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'lab_20261028'))
import verify_g0_g1 as v  # noqa: E402

FIG = os.path.join(HERE, 'figures')
BAGS = v.BAGS
L1 = 'run_20261102_161823_l1'
REP = 'run_20261102_162635_g2c_rep'
REP2 = 'run_20261102_163435_g2c_rep2'
D1 = 'run_20261102_164226_d1'
G1B_LONG = 'run_20261102_165217_g1b_long'
AB_ON = 'run_20261102_165550_ab_bt_on'
AB_OFF = 'run_20261102_165734_ab_bt_off'
G0 = 'run_20261028_133125_g0'
G1B = 'run_20261028_133722_g1b'
G2C = 'run_20261028_154011_g2c'
CLOUDS = ('/j100_0948/sensors/lidar3d_0/points', '/treadmill/reference_cloud')


def read(name, topics=None):
    """As verify_g0_g1.read, without the clouds unless topics asks for them."""
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=BAGS + name, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = list(topics) if topics else [t for t in types if t not in CLOUDS]
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in want if t in types]))
    out, n = collections.defaultdict(list), collections.Counter()
    while r.has_next():
        topic, data, t = r.read_next()
        n[topic] += 1
        out[topic].append((t * 1e-9, deserialize_message(data, get_message(types[topic]))))
    t0 = rosbag2_py.Info().read_metadata(BAGS + name, 'mcap').starting_time.nanoseconds / 1e9
    return out, n, t0


v.read = read      # verify_g0_g1.diagnose reads through this


def ma(x, n=10):
    return np.convolve(x, np.ones(n) / n, 'valid')


def wander_stats(t, x, nl=10):
    """1 s MA of a 10 Hz series [same unit]: std of the MA, peak distance from its first-2 s mean, white-noise expectation from the scan-to-scan noise."""
    m = ma(x, nl)
    first = x[t < t[0] + 2.0].mean()
    s2s = np.diff(x).std() / np.sqrt(2)
    return dict(raw=x.std(), s2s=s2s, ma_std=m.std(), white_ma=s2s / np.sqrt(nl), peak=np.abs(m - first).max())


def periodogram(t, x):
    """Hann periodogram of the linearly detrended series, as amplitude [unit of x]: (f, amp)."""
    dt = np.median(np.diff(t))
    tu = np.arange(t[0], t[-1], dt)
    u = np.interp(tu, t, x)
    u = u - np.polyval(np.polyfit(tu, u, 1), tu)
    w = np.hanning(len(u))
    return np.fft.rfftfreq(len(u), dt), 2 * np.abs(np.fft.rfft(u * w)) / w.sum()
