"""Terminal console for station keeping (operator tool).

e engage, d disengage, r capture the lidar reference and reset the estimator (belt stopped, robot at rest at x0),
x reset the supervisor's estop, q quit (the controller keeps its mode).
The status line shows mode, pose error, belt speed estimate, why the estimate is invalid, the supervisor state and
the last refusal.  Reads /treadmill/state only to refuse the capture while the belt runs.
"""
import atexit
import os
import select
import shutil
import signal
import sys
import termios
import tty

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from erdem_treadmill_msgs.msg import TreadmillEstimate, TreadmillState
from erdem_treadmill_tools.console_logic import capture_refusal, invalid_reason, parse_mode, status_line

HELP = 'e engage  d disengage  r reference + estimator reset  x reset estop  q quit'
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class Console(Node):
    def __init__(self):
        super().__init__('station_keeping_console')
        ns = self.declare_parameter('robot_ns', 'j100_0000').value
        self.setpoint = (self.declare_parameter('setpoint_x', 0.03).value, 0.0, 0.0)
        self.est = None
        self.est_t = None
        self.state = None
        self.ref_points = None
        self.reject = ''
        self.mode = 'disengaged'
        self.mode_reason = ''
        self.sup = ''
        self.robot_speed = None
        self.message = ''
        self.message_t = 0.0
        self.pending = None        # (future, what, next_step)
        self.create_subscription(TreadmillEstimate, '/treadmill/estimate', self.on_est, 10)
        self.create_subscription(TreadmillState, '/treadmill/state', lambda m: setattr(self, 'state', m), 10)
        self.create_subscription(PointCloud2, '/treadmill/reference_cloud',
                                 lambda m: setattr(self, 'ref_points', m.width * m.height), LATCHED)
        self.create_subscription(String, '/treadmill/lidar_rejects', lambda m: setattr(self, 'reject', m.data), 10)
        self.create_subscription(String, '/treadmill/supervisor_status', lambda m: setattr(self, 'sup', m.data), 10)
        self.create_subscription(String, '/treadmill/controller/status', self.on_mode, LATCHED)
        self.create_subscription(Odometry, f'/{ns}/platform/odom/filtered',
                                 lambda m: setattr(self, 'robot_speed', m.twist.twist.linear.x), 10)
        self.engage = self.create_client(SetBool, '/treadmill/controller/engage')
        self.capture = self.create_client(Trigger, '/lidar_localizer/capture_reference')
        self.ekf_reset = self.create_client(Trigger, '/treadmill_ekf/reset')
        self.estop_reset = self.create_client(Trigger, '/safety_supervisor/reset_estop')

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def say(self, text):
        self.message, self.message_t = text, self.now_s()

    def on_est(self, m):
        self.est, self.est_t = m, self.now_s()

    def on_mode(self, m):
        engaged, reason = parse_mode(m.data)
        self.mode = 'engaged' if engaged else 'disengaged'
        if reason != self.mode_reason:          # the status is re-published at 2 Hz: report changes only
            if reason.startswith('engage refused'):
                self.say(reason)
            elif reason == 'teleop':
                self.say('disengaged by teleop: engage again with e')
        self.mode_reason = reason

    def valid_reason(self):
        age = 1e9 if self.est_t is None else self.now_s() - self.est_t
        return invalid_reason(self.ref_points, self.est, age, self.reject)

    def call(self, client, request, what, then=None):
        if self.pending:
            self.say('busy: ' + self.pending[1])
            return
        if not client.service_is_ready():
            self.say(f'{what}: service not available (is the control stack running?)')
            return
        self.say(what + ' ...')
        self.pending = (client.call_async(request), what, then)

    def poll(self):
        if not self.pending or not self.pending[0].done():
            return
        fut, what, then = self.pending
        self.pending = None
        res = fut.result()
        text = res.message or ('ok' if res.success else 'failed')
        self.say(text if text.startswith(what) else f'{what}: {text}')
        if res.success and then:
            then()

    def on_key(self, k):
        if k == 'e':
            self.call(self.engage, SetBool.Request(data=True), 'engage')
        elif k == 'd':
            self.call(self.engage, SetBool.Request(data=False), 'disengage')
        elif k == 'x':
            self.call(self.estop_reset, Trigger.Request(), 'reset estop')
        elif k == 'r':
            why = capture_refusal(
                None if self.state is None else self.state.speed,
                0.0 if self.state is None else self.state.speed_target, self.robot_speed, self.mode == 'engaged')
            if why:
                self.say('reference refused: ' + why)
                return
            self.call(self.capture, Trigger.Request(), 'capture reference',
                      then=lambda: self.call(self.ekf_reset, Trigger.Request(), 'estimator reset'))

    def line(self):
        if self.message and self.now_s() - self.message_t > 15.0 and not self.pending:
            self.message = ''
        return status_line(self.mode, self.est, self.valid_reason(), self.setpoint, self.sup, self.message,
                           shutil.get_terminal_size().columns)


def main():
    if not sys.stdin.isatty():
        sys.exit('station_keeping_console needs a terminal on stdin')
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)

    def restore():
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
    atexit.register(restore)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))

    rclpy.init()
    node = Console()
    tty.setcbreak(fd)
    print(HELP + '\r')
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            node.poll()
            if select.select([fd], [], [], 0)[0]:
                keys = os.read(fd, 32).decode(errors='ignore')
                if 'q' in keys:
                    break
                for k in keys:
                    node.on_key(k)
            sys.stdout.write('\r\x1b[K' + node.line())
            sys.stdout.flush()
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
