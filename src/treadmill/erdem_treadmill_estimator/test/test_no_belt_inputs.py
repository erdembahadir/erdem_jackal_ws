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
]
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
