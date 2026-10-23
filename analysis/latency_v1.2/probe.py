#!/usr/bin/env python3
"""Command-path latency probe (sim time).  Records, per message, the header stamp and the arrival time on the node (sim) clock for
estimate -> controller -> supervisor -> twist_mux -> platform controller.  usage: probe.py OUT.npz   (stop with Ctrl-C / SIGINT; saves then)
Topics: /treadmill/estimate, /treadmill/oracle_estimate, /treadmill/cmd_vel_raw (controller output), /j100_0000/cmd_vel (supervisor output),
/j100_0000/platform/cmd_vel (twist_mux output = platform controller input), /j100_0000/platform_velocity_controller/cmd_vel_out (platform controller
update, 50 Hz), /j100_0000/platform/odom."""
import signal
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from erdem_treadmill_msgs.msg import TreadmillEstimate

TOPICS = {
    'est': ('/treadmill/estimate', TreadmillEstimate), 'ora': ('/treadmill/oracle_estimate', TreadmillEstimate),
    'raw': ('/treadmill/cmd_vel_raw', TwistStamped), 'sup': ('/j100_0000/cmd_vel', TwistStamped),
    'mux': ('/j100_0000/platform/cmd_vel', TwistStamped),
    'plat': ('/j100_0000/platform_velocity_controller/cmd_vel_out', TwistStamped), 'odom': ('/j100_0000/platform/odom', Odometry)}


class Probe(Node):
    def __init__(self):
        super().__init__('latency_probe', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.rec = {k: [] for k in TOPICS}
        qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE)
        for k, (t, ty) in TOPICS.items():
            self.create_subscription(ty, t, lambda m, k=k: self.cb(k, m), qos)

    def cb(self, k, m):
        v = m.twist.linear.x if hasattr(m, 'twist') and hasattr(m.twist, 'linear') else (m.twist.twist.linear.x if k == 'odom' else m.belt_speed)
        self.rec[k].append((self.get_clock().now().nanoseconds * 1e-9, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, v))


rclpy.init()
n = Probe()
stop = []
signal.signal(signal.SIGINT, lambda *a: stop.append(1))
signal.signal(signal.SIGTERM, lambda *a: stop.append(1))
while not stop:
    rclpy.spin_once(n, timeout_sec=0.1)
np.savez(sys.argv[1], **{k: np.array(v).reshape(-1, 3) for k, v in n.rec.items()})
print({k: len(v) for k, v in n.rec.items()})
