"""Controller and supervisor on a controlled sim clock: dt = 0, backward jump, forward jump.

Starts the real controller_node and safety_supervisor with use_sim_time:=true, publishes /clock and a valid estimate / command
from this test and watches the outputs.  The controller must keep running after a backward jump."""
import os
import random
import subprocess
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TwistStamped
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from erdem_treadmill_msgs.msg import TreadmillEstimate

PREFIX = os.path.join(get_package_prefix('erdem_treadmill_control'), 'lib', 'erdem_treadmill_control')


class Harness:

    def __init__(self):
        self.node = rclpy.create_node('clock_test')
        self.clock = self.node.create_publisher(Clock, '/clock', 10)
        self.est = self.node.create_publisher(TreadmillEstimate, '/treadmill/estimate', 10)
        self.raw = self.node.create_publisher(TwistStamped, '/treadmill/cmd_vel_raw', 10)
        self.raw_out, self.sup_out, self.events = [], [], []
        self.node.create_subscription(TwistStamped, '/treadmill/cmd_vel_raw', lambda m: None, 10)
        self.node.create_subscription(TwistStamped, '/j100_0000/cmd_vel', lambda m: self.sup_out.append(m), 50)
        self.node.create_subscription(String, '/treadmill/supervisor_event', lambda m: self.events.append(m.data), 50)
        self.ctrl_out = []
        self.node.create_subscription(TwistStamped, '/treadmill/cmd_vel_raw', lambda m: self.ctrl_out.append(m) if (m.header.stamp.sec or m.header.stamp.nanosec) else None, 50)   # the test's own commands have stamp 0
        self.t = 0.0

    def set_clock(self, t):
        self.t = t
        c = Clock()
        c.clock.sec, c.clock.nanosec = int(t), int((t % 1) * 1e9)
        self.clock.publish(c)

    def publish_data(self, publish_cmd):
        e = TreadmillEstimate()
        e.header.stamp.sec, e.header.stamp.nanosec = int(self.t), int((self.t % 1) * 1e9)
        e.valid, e.belt_speed, e.lidar_age = True, 0.3, 0.0
        self.est.publish(e)
        if publish_cmd:
            m = TwistStamped()
            m.twist.linear.x = 0.3
            self.raw.publish(m)

    def run(self, t0, t1, step=0.01, publish_cmd=False):
        """Advance the sim clock from t0 to t1 in steps, publishing the estimate (and a command) each step."""
        t = t0
        while t < t1 - 1e-9:
            t += step
            self.set_clock(t)
            self.publish_data(publish_cmd)
            for _ in range(8):                             # one spin_once handles one callback only
                rclpy.spin_once(self.node, timeout_sec=0.0)
            time.sleep(0.004)
        end = time.time() + 0.4                            # the nodes see /clock a little later than it is published
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)


@pytest.fixture(scope='module')
def harness():
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))
    rclpy.init()
    h = Harness()
    procs = []
    for exe in ('controller_node', 'safety_supervisor'):
        procs.append(subprocess.Popen(
            [os.path.join(PREFIX, exe), '--ros-args', '-p', 'use_sim_time:=true'],
            stdout=open(f'/tmp/claude-1000/-home-erdem/4009d8a1-8e6e-45bb-b6d9-14cc71498b07/scratchpad/{exe}.log', 'w'), stderr=subprocess.STDOUT))
    h.procs = procs
    time.sleep(1.5)
    h.set_clock(100.0)
    h.run(100.0, 101.0, publish_cmd=True)
    yield h
    for p in procs:
        p.terminate()
        p.wait(timeout=5)
    h.node.destroy_node()
    rclpy.shutdown()


def settle(h, wall=0.4):
    """Let everything in flight arrive (the nodes see /clock a little later than this test publishes it)."""
    end = time.time() + wall
    while time.time() < end:
        rclpy.spin_once(h.node, timeout_sec=0.02)


def count_since(msgs, n0):
    return len(msgs) - n0


def test_runs_on_the_sim_clock(harness):
    h = harness
    n0 = len(h.ctrl_out)
    h.run(h.t, h.t + 2.0, publish_cmd=True)
    assert count_since(h.ctrl_out, n0) > 30               # 50 Hz sim time = up to 100 cycles; the test clock is coarse
    assert all(p.poll() is None for p in h.procs)


def test_dt_zero_clock_does_not_advance(harness):
    h = harness
    settle(h)
    n0 = len(h.ctrl_out)
    for _ in range(100):                                   # same clock value over and over: no new cycle, no crash
        h.set_clock(h.t)
        h.publish_data(True)
        for _ in range(8):
            rclpy.spin_once(h.node, timeout_sec=0.0)
        time.sleep(0.003)
    settle(h)
    assert count_since(h.ctrl_out, n0) <= 2
    h.run(h.t, h.t + 1.0, publish_cmd=True)
    assert all(p.poll() is None for p in h.procs)


def test_backward_jump_controller_keeps_running(harness):
    h = harness
    settle(h)
    t_before = h.t
    h.set_clock(t_before - 50.0)                           # sim reset 50 s back
    h.run(h.t, h.t + 0.3, publish_cmd=True)                # let the fresh estimate arrive on the new time line
    n0 = len(h.ctrl_out)
    h.run(h.t, h.t + 2.0, publish_cmd=True)
    assert count_since(h.ctrl_out, n0) > 30, 'controller stopped after a backward clock jump'
    assert h.ctrl_out[-1].header.stamp.sec < t_before      # stamps are on the new (earlier) time line
    assert all(p.poll() is None for p in h.procs)


def test_backward_jump_supervisor_output_sane(harness):
    h = harness
    n0 = len(h.sup_out)
    h.run(h.t, h.t + 2.0, publish_cmd=True)
    assert count_since(h.sup_out, n0) > 30
    v = [m.twist.linear.x for m in h.sup_out[-50:]]
    assert all(-0.01 <= x <= 0.31 for x in v), v          # accel clamp never drives the output the wrong way
    assert not any(e.startswith('estop') for e in h.events), h.events


def test_forward_jump(harness):
    h = harness
    h.set_clock(h.t + 100.0)
    h.run(h.t, h.t + 0.5, publish_cmd=True)                # fresh data on the new time line
    n0, s0 = len(h.ctrl_out), len(h.sup_out)
    h.run(h.t, h.t + 2.0, publish_cmd=True)
    assert count_since(h.ctrl_out, n0) > 30, 'controller stopped after a forward clock jump'
    assert count_since(h.sup_out, s0) > 30
    assert all(p.poll() is None for p in h.procs)
