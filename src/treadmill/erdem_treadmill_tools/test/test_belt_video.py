"""belt_video (offline AprilTag belt-speed ground truth) on a synthetic video with a known belt-speed profile, the bag
alignment on a synthetic estimate series, and the offline-only guard (no ROS publisher / subscriber in the tool)."""
import os
import re

import numpy as np
import pytest

from erdem_treadmill_tools import belt_video as B
from erdem_treadmill_tools import belt_video_synth as S

V1 = 1.0 / 3.6


@pytest.fixture(scope='module')
def synth(tmp_path_factory):
    path = str(tmp_path_factory.mktemp('belt_video') / 'synth.avi')
    T = S.write_video(path, duration=20.0)
    R = B.analyse(path, loop_length=T['loop_length'])
    return T, R


def test_tags_detected(synth):
    _, R = synth
    assert R['n_detections'] > 400, R['n_detections']


def test_steady_speed_within_1_percent(synth):
    _, R = synth
    k = (R['t'] > 8) & (R['t'] < 19)
    v = np.median(R['v'][k])
    assert abs(v - V1) / V1 < 0.01, v


def test_belt_start_within_0p1_s(synth):
    T, R = synth
    assert R['t_start'] is not None
    assert abs(R['t_start'] - T['t_start']) < 0.1, (R['t_start'], T['t_start'])


def test_lap_speed_and_loop_length(synth):
    T, R = synth
    assert len(R['laps']) >= 2, R['laps']
    for _, a, b, lap, sp, L_int in R['laps']:
        if a > 6.0:                                   # laps that start at steady speed
            assert abs(sp - V1) / V1 < 0.005, (a, sp)
            assert abs(L_int - T['loop_length']) / T['loop_length'] < 0.02, (a, L_int)


def test_alignment_with_a_bag_series(synth):
    """The robot's belt-speed estimate as a bag would hold it: other clock (offset), EKF-like lag, noise."""
    _, R = synth
    offset_true, tau = 1234.5, 0.15
    t_bag = np.arange(0.0, 20.0, 0.01)
    v_true = S.profile_ramp(t_bag)
    v_est = np.zeros_like(v_true)
    for k in range(1, len(t_bag)):
        v_est[k] = v_est[k - 1] + 0.01 / tau * (v_true[k] - v_est[k - 1])
    v_est += np.random.default_rng(1).normal(0, 0.003, len(v_est))
    off, _, _ = B.align(R['t'], R['v'], t_bag + offset_true, v_est)
    # the estimate crosses vb_detect ~tau later than the belt: the measured offset includes that lag (documented)
    assert abs(off - offset_true - tau) < 0.15, off


def test_cli_writes_csv(tmp_path, synth):
    T, _ = synth
    path = str(tmp_path / 'v.avi')
    S.write_video(path, duration=8.0)
    est = tmp_path / 'est.csv'
    t = np.arange(0, 8, 0.01)
    est.write_text('t,belt_speed\n' + '\n'.join(f'{a:.3f},{b:.5f}' for a, b in zip(t + 50, S.profile_ramp(t))))
    assert B.main([path, '--loop-length', '2.9', '--estimate-csv', str(est), '--out', str(tmp_path / 'out')]) == 0
    assert (tmp_path / 'out' / 'tag_speed.csv').exists() and (tmp_path / 'out' / 'laps.csv').exists()


def test_offline_only_no_ros_io():
    """Ground truth must never become an input to the estimator / controller / supervisor: the tool has no publisher,
    subscriber, node or topic of its own (it only reads files)."""
    src = open(B.__file__, encoding='utf-8').read() + open(S.__file__, encoding='utf-8').read()
    for pat in (r'create_publisher', r'create_subscription', r'\bNode\(', r'rclpy\.init', r'\.publish\(', r"'/treadmill/(?!estimate')"):
        assert re.search(pat, src) is None, pat


def test_guard_covers_belt_video():
    """The estimator / controller static guard forbids the tool, the camera and their data by name."""
    here = os.path.dirname(os.path.abspath(__file__))
    guard = os.path.join(here, '..', '..', 'erdem_treadmill_estimator', 'test', 'test_no_belt_inputs.py')
    text = open(guard, encoding='utf-8').read()
    for name in ('belt_video', 'apriltag', 'ground_truth', 'depthai', 'oak', 'record_oakd'):
        assert name in text.lower(), name


def test_camera_recorder_is_offline_only():
    """record_oakd.py: DepthAI over USB on this PC, no ROS, no network publication."""
    here = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(here, '..', '..', '..', '..', 'docs', 'ground_truth', 'record_oakd.py')
    src = open(path, encoding='utf-8').read()
    for pat in (r'import\s+rclpy', r'from\s+rclpy', r'create_publisher', r'socket\.', r'zenoh', r'ROS_DOMAIN_ID'):
        assert re.search(pat, src) is None, pat


@pytest.fixture(scope='module')
def camera_run(tmp_path_factory):
    """A recording as record_oakd.py writes it: host wall-clock timestamps (with dropped frames) and intrinsics."""
    path = str(tmp_path_factory.mktemp('oakd') / 'video.avi')
    T = S.write_video(path, duration=20.0, t_wall0=1.7e9, drop=(100, 101, 300))
    R = B.analyse(path, loop_length=T['loop_length'], timestamps=path + '_frames.csv', intrinsics=path + '_intrinsics.json')
    return T, R


def test_intrinsics_pnp_speed_within_0p5_percent(camera_run):
    _, R = camera_run
    k = (R['t'] - 1.7e9 > 8) & (R['t'] - 1.7e9 < 19)
    v = np.median(R['v'][k])
    assert abs(v - V1) / V1 < 0.005, v


def test_host_timestamps_and_belt_start(camera_run):
    T, R = camera_run
    assert abs(R['t_start'] - 1.7e9 - T['t_start']) < 0.05, R['t_start'] - 1.7e9
    for _, a, b, lap, sp, L_int in R['laps']:
        if a - 1.7e9 > 6.0:
            assert abs(sp - V1) / V1 < 0.005, sp
