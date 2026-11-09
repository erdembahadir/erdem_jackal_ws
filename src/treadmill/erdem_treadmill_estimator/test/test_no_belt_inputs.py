"""The belt speed must be estimated onboard: estimator and controller packages must not read any external
belt-speed source (Gazebo's commanded speed, /treadmill/state, FTMS ...). Those are evaluation ground truth."""
import os
import re

import pytest

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
PACKAGE_GLOBS = ('erdem_treadmill_estimator', 'erdem_treadmill_control')   # estimator + (future) controller
FORBIDDEN = [
    r'/treadmill/state', r'/treadmill/cmd_speed', r'/treadmill/cmd_incline', r'/treadmill/gz/',
    r'\bTreadmillState\b', r'treadmill_state', r'ftms', r'FTMS',
    r'/treadmill/cmd_(?!vel_raw\b)',                # any belt command topic, also future ones (cmd_vel_raw is the controller output)
    r'(?i)fitness_?machine', r'(?i)2ACD', r'(?i)2AD[3-9A-F](?![0-9A-F])', r'\bbleak\b',   # FTMS (BLE treadmill) in any form
    r'belt_video', r'(?i)apriltag', r'(?i)ground_truth',  # offline video ground truth (erdem_treadmill_tools belt_video)
    r'(?i)depthai', r'(?i)oak-?d\b', r'record_oakd',       # ground-truth camera (docs/ground_truth/record_oakd.py)
    r'bms/state', r'\bBatteryState\b',                   # battery: recorded for the lab rule only, never an input
]
# every /treadmill/<topic> an estimator or controller package may mention (all others are forbidden)
ALLOWED_TOPICS = {
    'estimate', 'lidar_pose', 'reference_cloud', 'icp_source',            # estimator
    'cmd_vel_raw', 'control_debug', 'supervisor_status', 'supervisor_event', 'estop_request',  # controller / supervisor
    'controller/engage', 'controller/status',                                             # controller engage service / mode
    'lidar_rejects',                                                                     # EKF reject log
}
EXTENSIONS = ('.cpp', '.hpp', '.h', '.py', '.yaml', '.yml', '.launch', '.xml', '.txt', '.cmake')


def package_files():
    for entry in sorted(os.listdir(SRC)):
        if not any(entry.startswith(g) for g in PACKAGE_GLOBS):
            continue
        for root, _, files in os.walk(os.path.join(SRC, entry)):
            if os.sep + 'test' in root or '__pycache__' in root or os.sep + 'build' in root:
                continue
            for f in files:
                if f.endswith(EXTENSIONS):
                    yield os.path.join(root, f)


def test_there_is_something_to_check():
    assert list(package_files()), 'no estimator/controller sources found'


@pytest.mark.parametrize('path', list(package_files()))
def test_no_external_belt_speed_input(path):
    text = open(path, encoding='utf-8', errors='ignore').read()
    for pat in FORBIDDEN:
        m = re.search(pat, text)
        assert m is None, f'{path} refers to {m.group(0)!r}: the belt speed must come from the onboard estimate only'


@pytest.mark.parametrize('path', list(package_files()))
def test_only_allowed_treadmill_topics(path):
    text = open(path, encoding='utf-8', errors='ignore').read()
    for name in re.findall(r'/treadmill/([A-Za-z_]+(?:/[A-Za-z_]+)*)', text):
        assert name in ALLOWED_TOPICS, f'{path} uses /treadmill/{name}, which is not an allowed topic'


@pytest.mark.parametrize('path', list(package_files()))
def test_estop_request_is_publish_only_and_control_only(path):
    text = open(path, encoding='utf-8', errors='ignore').read()
    if 'estop_request' not in text:
        return
    pkg = os.path.relpath(path, SRC).split(os.sep)[0]
    assert pkg.startswith('erdem_treadmill_control'), f'{path}: only the control package may use /treadmill/estop_request'
    assert not re.search(r'create_subscription[^;]{0,300}estop_request', text, re.S), \
        f'{path} subscribes to /treadmill/estop_request: the supervisor may only publish it'
