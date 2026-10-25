"""Recording B on the robot: the estimator-relevant topics on the STOPPED belt, for the offline estimator evaluation
(robot_timing.sh, replay_eval.py) and the placement sensitivity of the teach-and-hold reference.

  ros2 run erdem_treadmill_tools record_b                       # robot (namespace j100_0948)
  ros2 run erdem_treadmill_tools record_b --ros-args -p namespace:=j100_0000 -p scale:=0.2    # sim, short

Phases (the operator moves the robot BY HAND between phases, then steps away and presses Enter):
  1 static at the tape mark (x0)            60 s
  2 offset +2 cm lateral (to the left)      30 s
  3 back at the tape mark                   20 s
  4 offset +5 cm longitudinal (to console)  30 s
  5 back at the tape mark                   20 s
Each phase start / end is published on /<ns>/recording_b/event (std_msgs/String) and recorded in the same bag.
Bag: ~/erdem_jackal_data/bags/recording_b_<timestamp>/ (lidar, both IMUs, joint states, odometry, tf, events, and
/treadmill/state when the FTMS logger runs: evaluation only).  The lidar is ~33 MB/s: 160 s = ~5.3 GB.
"""
import datetime
import os
import shutil
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

TOPICS = ['sensors/lidar3d_0/points', 'sensors/imu_0/data', 'sensors/camera_0/imu/data', 'platform/joint_states',
          'platform/odom', 'platform/odom/filtered', 'tf', 'tf_static', 'recording_b/event']
PHASES = [  # (event, instruction, seconds)
    ('static', 'Robot at the tape mark (x0, y = 0, facing the console), belt STOPPED, nobody touching it.', 60),
    ('offset_lateral_+0.02', 'Move the robot 2 cm to the LEFT (+y), same heading. Step away.', 30),
    ('back_at_mark_1', 'Move the robot back to the tape mark. Step away.', 20),
    ('offset_longitudinal_+0.05', 'Move the robot 5 cm FORWARD (toward the console, +x). Step away.', 30),
    ('back_at_mark_2', 'Move the robot back to the tape mark. Step away.', 20),
]
LIDAR_MB_S = 33.0


def main():
    rclpy.init()
    node = Node('record_b')
    ns = node.declare_parameter('namespace', 'j100_0948').value.strip('/')
    scale = float(node.declare_parameter('scale', 1.0).value)
    out_dir = os.path.expanduser(node.declare_parameter('out_dir', '~/erdem_jackal_data/bags').value)
    interactive = node.declare_parameter('interactive', sys.stdin.isatty()).value
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    pub = node.create_publisher(String, f'/{ns}/recording_b/event', latched)

    total = sum(p[2] for p in PHASES) * scale
    os.makedirs(out_dir, exist_ok=True)
    free_gb = shutil.disk_usage(out_dir).free / 1e9
    need_gb = total * LIDAR_MB_S / 1e3 * 1.5
    print(f'Recording B: {len(PHASES)} phases, {total:.0f} s of holds, ~{total * LIDAR_MB_S / 1e3:.1f} GB; free {free_gb:.0f} GB')
    if free_gb < need_gb:
        print(f'REFUSED: less than {need_gb:.1f} GB free in {out_dir}')
        return 2
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    path = os.path.join(out_dir, f'recording_b_{stamp}')
    topics = [f'/{ns}/{t}' for t in TOPICS] + ['/treadmill/state']
    bag = subprocess.Popen(['ros2', 'bag', 'record', '-o', path] + topics,
                           stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, start_new_session=True)
    print(f'recording {path}')
    time.sleep(3.0)

    def event(text):
        pub.publish(String(data=text))
        rclpy.spin_once(node, timeout_sec=0.05)
        print(f'  [{datetime.datetime.now():%H:%M:%S}] event {text}')

    status = 0
    try:
        for i, (name, what, secs) in enumerate(PHASES, 1):
            print(f'\nPhase {i}/{len(PHASES)}: {what}')
            if interactive:
                input('  Press Enter when the robot is in place and nobody touches it ... ')
            event(f'{name},start')
            end = time.time() + secs * scale
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.2)
                print(f'\r  holding {name}: {end - time.time():5.1f} s left ', end='', flush=True)
            print()
            event(f'{name},end')
        print('\nall phases done')
    except (KeyboardInterrupt, EOFError):
        print('\nABORTED: the bag is kept, the events show how far it got')
        status = 1
    finally:
        time.sleep(1.0)
        os.killpg(bag.pid, signal.SIGINT)
        try:
            bag.wait(timeout=30)
        except subprocess.TimeoutExpired:
            os.killpg(bag.pid, signal.SIGKILL)
        print(f'bag: {path}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return status


if __name__ == '__main__':
    sys.exit(main())
