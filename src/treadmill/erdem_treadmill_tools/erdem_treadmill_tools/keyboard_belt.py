"""Keyboard control of the treadmill belt (operator tool).

Publishes /treadmill/cmd_speed and /treadmill/cmd_incline (std_msgs/Float64, m/s and %) on every key press and at 2 Hz.
Shows the commanded and the actual (/treadmill/state) values and the supervisor's ESTOP request.
Keys: Up/Down speed +-0.05, PgUp/PgDn +-0.2 m/s, Right/Left incline +-1 %, 1-8 speed 0.3..1.0 m/s,
space speed 0, i incline 0, q speed 0 and quit.

Operator tool only: the estimator and the controller must never subscribe to what it publishes.
"""
import atexit
import os
import select
import signal
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64

from erdem_treadmill_msgs.msg import TreadmillState
from erdem_treadmill_tools.belt_logic import BeltCommand, tokenize

HELP = ('Up/Down speed +-0.05  PgUp/PgDn +-0.2  Right/Left incline +-1  1-8 speed 0.3..1.0  '
        'space speed 0  i incline 0  q stop+quit')


class KeyboardBelt(Node):
    def __init__(self):
        super().__init__('keyboard_belt')
        self.cmd = BeltCommand(
            min_speed=self.declare_parameter('min_speed', 0.28).value,
            max_speed=self.declare_parameter('max_speed', 1.0).value,
            incline_min=self.declare_parameter('incline_min', 0.0).value,
            incline_max=self.declare_parameter('incline_max', 15.0).value)
        self.state = None
        self.estop = False
        self.synced = False     # the command starts from the belt's accepted targets, so starting the tool changes nothing
        self.pub_speed = self.create_publisher(Float64, '/treadmill/cmd_speed', 10)
        self.pub_incline = self.create_publisher(Float64, '/treadmill/cmd_incline', 10)
        self.create_subscription(TreadmillState, '/treadmill/state', self.on_state, 10)
        self.create_subscription(
            Bool, '/treadmill/estop_request', self.on_estop,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_timer(0.5, self.publish)

    def on_state(self, msg):
        self.state = msg
        if not self.synced:
            self.cmd.speed = msg.speed_target
            self.cmd.incline = msg.incline_target
            self.synced = True

    def on_estop(self, msg):
        self.estop = msg.data

    def publish(self):
        if self.synced:
            self.pub_speed.publish(Float64(data=float(self.cmd.speed)))
            self.pub_incline.publish(Float64(data=float(self.cmd.incline)))

    def on_keys(self, data):
        if not self.synced:
            return
        for key in tokenize(data):
            if self.cmd.press(key):
                self.publish()

    def status(self):
        if not self.synced:
            return 'waiting for /treadmill/state ...'
        s = self.state
        return (f'cmd {self.cmd.speed:.2f} m/s {self.cmd.incline:.0f} %  |  '
                f'actual {s.speed:.2f} m/s {s.incline:.1f} %' + ('  |  ESTOP requested' if self.estop else ''))


def main():
    if not sys.stdin.isatty():
        sys.exit('keyboard_belt needs a terminal on stdin')
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)

    def restore():
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
    atexit.register(restore)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))

    rclpy.init()
    node = KeyboardBelt()
    tty.setcbreak(fd)        # keys without Enter; Ctrl-C still works
    print(HELP + '\r')
    try:
        while rclpy.ok() and not node.cmd.quit:
            rclpy.spin_once(node, timeout_sec=0.05)
            if select.select([fd], [], [], 0)[0]:
                node.on_keys(os.read(fd, 32).decode(errors='ignore'))
            sys.stdout.write('\r\x1b[K' + node.status())
            sys.stdout.flush()
        if node.cmd.quit:
            for _ in range(3):      # best effort: make sure the stop reaches the belt
                node.publish()
                rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        restore()
        sys.stdout.write('\n')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
