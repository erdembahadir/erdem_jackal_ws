"""Supervised bag recorder for real station-keeping runs (same BagRecorder as sysid / record_b: --topics, start check,
SIGINT -> SIGTERM -> SIGKILL, bag verified with message counts).  Records nothing that commands the robot.

  ros2 run erdem_treadmill_tools run_recorder --ros-args -p label:=g2_0278 [-p raw_lidar:=true] [-p robot_ns:=j100_0948]

Stops on Ctrl-C (or q + Enter).  Bags: ~/erdem_jackal_data/bags/run_<time>_<label>.  raw_lidar adds the XT32 cloud
(~2 GB/min) and tf for an offline estimator replay.
"""
import datetime
import os
import select
import sys

from erdem_treadmill_tools.bag_recorder import BagRecorder

TREADMILL_TOPICS = ['/treadmill/estimate', '/treadmill/lidar_pose', '/treadmill/lidar_rejects', '/treadmill/control_debug',
                    '/treadmill/cmd_vel_raw', '/treadmill/controller/status', '/treadmill/supervisor_status',
                    '/treadmill/supervisor_event', '/treadmill/estop_request',
                    '/treadmill/state']        # FTMS logger (operator side): evaluation ground truth only
ROBOT_TOPICS = ['cmd_vel',                     # supervisor output = twist_mux 'external' input
                'platform/cmd_vel',            # twist_mux output to the platform
                'joy_teleop/cmd_vel', 'twist_marker_server/cmd_vel', 'rc_teleop/cmd_vel',
                'platform/joint_states', 'sensors/imu_0/data', 'platform/odom', 'platform/odom/filtered',
                'platform/bms/state', 'platform/emergency_stop', 'platform/safety_stop']
RAW_TOPICS = ['sensors/lidar3d_0/points', 'tf', 'tf_static']


def topics(ns, raw_lidar):
    return TREADMILL_TOPICS + [f'/{ns}/{t}' for t in ROBOT_TOPICS + (RAW_TOPICS if raw_lidar else [])]


def main():
    import rclpy
    rclpy.init()
    node = rclpy.create_node('run_recorder')
    ns = node.declare_parameter('robot_ns', 'j100_0948').value
    label = node.declare_parameter('label', 'run').value
    raw = node.declare_parameter('raw_lidar', False).value
    out_dir = os.path.expanduser(node.declare_parameter('out_dir', '~/erdem_jackal_data/bags').value)
    node.destroy_node()
    rclpy.shutdown()
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, f'run_{datetime.datetime.now():%Y%m%d_%H%M%S}_{label}')
    rec = BagRecorder(path, topics(ns, raw))
    if not rec.start():
        sys.exit(1)
    print(f'recording {path} ({len(rec.topics)} topics{", raw lidar ~2 GB/min" if raw else ""}); Ctrl-C or q + Enter stops')
    try:
        while True:
            if select.select([sys.stdin], [], [], 1.0)[0] and sys.stdin.readline().strip() == 'q':
                break
            if rec.proc.poll() is not None:
                print(f'RECORDER DIED (code {rec.proc.returncode}): see {path}.record.log')
                break
    except KeyboardInterrupt:
        pass
    sys.exit(0 if rec.stop() is not None else 1)


if __name__ == '__main__':
    main()
