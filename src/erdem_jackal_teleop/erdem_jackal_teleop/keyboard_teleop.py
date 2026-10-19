import os
import re
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node

RATE_HZ = 20.0
KEY_TIMEOUT = 0.5  # s without a key event before the command drops to zero
SPEED_STEP = 1.1
LINEAR_RANGE = (0.1, 1.0)  # m/s
ANGULAR_RANGE = (0.2, 1.5)  # rad/s
STOP_REPEATS = 5

# Arrow keys arrive as ESC [ A..D or ESC O A..D, optionally with modifiers (ESC [ 1 ; 2 A).
_ARROW = re.compile(rb'\x1b[\[O](?:\d+(?:;\d+)*)?([ABCD])')
_PARTIAL = re.compile(rb'\x1b(?:\[[0-9;]*|O)?$')
_ARROW_NAMES = {b'A': 'up', b'B': 'down', b'C': 'right', b'D': 'left'}
_PLAIN = {b' ': 'space', b'q': 'quit', b'Q': 'quit', b'\x03': 'quit',
          b'+': 'faster', b'=': 'faster', b'-': 'slower', b'_': 'slower'}

# key -> (linear sign, angular sign); left rotation is positive z
DIRECTIONS = {'up': (1.0, 0.0), 'down': (-1.0, 0.0), 'left': (0.0, 1.0), 'right': (0.0, -1.0)}


def clamp(value, low, high):
    return max(low, min(high, value))


def parse_keys(data):
    """Split raw terminal bytes into key names. Returns (keys, unfinished escape bytes)."""
    keys = []
    pos = 0
    while pos < len(data):
        m = _ARROW.match(data, pos)
        if m:
            keys.append(_ARROW_NAMES[m.group(1)])
            pos = m.end()
            continue
        if _PARTIAL.match(data, pos):
            return keys, data[pos:]
        name = _PLAIN.get(data[pos:pos + 1])
        if name:
            keys.append(name)
        pos += 1
    return keys, b''


class KeyboardTeleop(Node):
    def __init__(self, fd):
        super().__init__('keyboard_teleop')
        namespace = self.declare_parameter('namespace', 'j100_0948').value.strip('/')
        self.max_linear = clamp(self.declare_parameter('max_linear', 0.3).value, *LINEAR_RANGE)
        self.max_angular = clamp(self.declare_parameter('max_angular', 0.8).value, *ANGULAR_RANGE)
        self.fd = fd
        self.pending = b''
        self.direction = (0.0, 0.0)
        self.last_key_time = 0.0
        self.quit = False
        topic = f'/{namespace}/cmd_vel' if namespace else '/cmd_vel'
        self.pub = self.create_publisher(TwistStamped, topic, 10)
        self.timer = self.create_timer(1.0 / RATE_HZ, self.tick)
        self.topic = topic
        self.cmd = (0.0, 0.0)

    def publish(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = linear
        msg.twist.angular.z = angular
        self.pub.publish(msg)
        self.cmd = (linear, angular)

    def handle_key(self, key, now):
        if key in DIRECTIONS:
            self.direction = DIRECTIONS[key]
            self.last_key_time = now
        elif key == 'space':
            self.direction = (0.0, 0.0)
        elif key == 'quit':
            self.direction = (0.0, 0.0)
            self.quit = True
        elif key == 'faster':
            self.scale_speed(SPEED_STEP)
        elif key == 'slower':
            self.scale_speed(1.0 / SPEED_STEP)

    def scale_speed(self, factor):
        self.max_linear = clamp(self.max_linear * factor, *LINEAR_RANGE)
        self.max_angular = clamp(self.max_angular * factor, *ANGULAR_RANGE)

    def read_keys(self):
        data = self.pending
        while select.select([self.fd], [], [], 0)[0]:
            chunk = os.read(self.fd, 1024)
            if not chunk:
                break
            data += chunk
        keys, self.pending = parse_keys(data)
        return keys

    def tick(self):
        now = time.monotonic()
        for key in self.read_keys():
            self.handle_key(key, now)
        if self.quit:
            return
        if now - self.last_key_time > KEY_TIMEOUT:
            self.direction = (0.0, 0.0)
        lin_sign, ang_sign = self.direction
        self.publish(lin_sign * self.max_linear, ang_sign * self.max_angular)
        self.print_status()

    def print_status(self):
        lin, ang = self.cmd
        sys.stdout.write(
            f'\rcmd lin {lin:+.2f} m/s  ang {ang:+.2f} rad/s | '
            f'max lin {self.max_linear:.2f} m/s  ang {self.max_angular:.2f} rad/s   ')
        sys.stdout.flush()

    def send_stop(self):
        for _ in range(STOP_REPEATS):
            self.publish(0.0, 0.0)
            time.sleep(1.0 / RATE_HZ)


def main(args=None):
    fd = sys.stdin.fileno()
    if not os.isatty(fd):
        sys.exit('keyboard_teleop needs an interactive terminal (stdin is not a TTY).')
    saved = termios.tcgetattr(fd)
    rclpy.init(args=args)
    node = KeyboardTeleop(fd)
    try:
        tty.setcbreak(fd)
        attrs = termios.tcgetattr(fd)
        attrs[3] &= ~termios.ISIG  # Ctrl+C arrives as a key (\x03) instead of SIGINT
        termios.tcsetattr(fd, termios.TCSADRAIN, attrs)
        print(f'Publishing TwistStamped to {node.topic} at {RATE_HZ:.0f} Hz.\n'
              'Arrows: drive (hold)   Space: stop   + / -: speed   q or Ctrl+C: quit')
        while rclpy.ok() and not node.quit:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.send_stop()
        except Exception:
            pass
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        print('\nstopped.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
