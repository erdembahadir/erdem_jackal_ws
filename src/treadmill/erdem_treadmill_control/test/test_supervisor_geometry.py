"""Supervisor limits are margins between the robot footprint and the belt end / hood / side edges (control.yaml geometry).

Robot 0.508 x 0.43 m, belt rear end x = -0.70, hood x = +0.70, side edges y = +-0.25 (measured belt 0.50 m); estop below 5 cm (x) / 5 mm (y) margin, warn below 10 cm / 15 mm.
Starts the real safety_supervisor with the defaults, a controlled /clock, and the test playing controller and estimator."""
import math
import os
import random
import subprocess
import time

import pytest
import rclpy

from test_supervisor_latency import EXE, Harness


@pytest.fixture()
def h():
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))
    rclpy.init()
    hh = Harness()
    p = subprocess.Popen([EXE, '--ros-args', '-p', 'use_sim_time:=true'], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    time.sleep(1.5)
    hh.set_clock(100.0)
    yield hh
    p.terminate()
    p.wait(timeout=5)
    hh.node.destroy_node()
    rclpy.shutdown()


def play(h, x=0.0, y=0.0, yaw=0.0, seconds=1.0):
    t1 = h.t + seconds
    while h.t < t1 - 1e-9:
        h.set_clock(h.t + 0.01)
        h.estimate(x, y, yaw)
        h.command(0.3)
        h.spin(0.02)
    h.spin(0.3)


def estops(h):
    return [e for e in h.events if e.startswith('estop')]


def test_centre_and_small_offsets_ok(h):
    play(h, 0.0, 0.0)
    play(h, 0.30, 0.02)                                   # margins: hood 0.70-0.554 = 0.146, side 0.25-0.215-0.02 = 0.015
    assert not estops(h), h.events


def test_old_symmetric_limit_no_longer_applies(h):
    play(h, 0.36, 0.0)                                    # old |x| > 0.35 estop; hood margin 0.70 - (0.36 + 0.254) = 0.086: warning only
    assert not estops(h), h.events


def test_hood_margin_estop(h):
    play(h, 0.40, 0.0)                                    # hood margin 0.046 < 0.05
    assert 'estop,longitudinal_limit' in h.events, h.events


def test_rear_belt_end_estop_is_asymmetric_free(h):
    play(h, -0.40, 0.0)                                   # rear margin 0.046 < 0.05
    assert 'estop,longitudinal_limit' in h.events, h.events


def test_side_edge_estop(h):
    play(h, 0.0, 0.042)                                   # side margin 0.25 - 0.215 - 0.042 = -0.007 < 0.005
    assert 'estop,lateral_limit' in h.events, h.events


def test_yaw_rotates_the_footprint(h):
    play(h, 0.0, 0.03, math.radians(5.0))                 # side margin 0.25 - (0.254 sin5 + 0.215 cos5 + 0.03) = -0.010 < 0.005
    assert 'estop,lateral_limit' in h.events, h.events
