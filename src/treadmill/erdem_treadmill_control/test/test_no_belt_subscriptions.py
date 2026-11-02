"""Runtime guard: the estimator and controller nodes, started with their real configuration, must not subscribe to any
belt / treadmill source (/treadmill/state, /treadmill/cmd_*, /treadmill/gz/*, FTMS, TreadmillState).  The static check
(erdem_treadmill_estimator/test/test_no_belt_inputs.py) reads the sources; this one asks the ROS graph.
Two configuration sets: sim (estimator.yaml, control.yaml) and robot (+ estimator_robot.yaml, control_robot.yaml and the
parameters control_robot.launch.py adds: gyro and teleop inputs of j100_0948)."""
import os
import random
import re
import subprocess
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory

NODES = [  # (package, executable, node name, config)
    ('erdem_treadmill_estimator', 'lidar_localizer', 'lidar_localizer', 'estimator.yaml'),
    ('erdem_treadmill_estimator', 'treadmill_ekf', 'treadmill_ekf', 'estimator.yaml'),
    ('erdem_treadmill_control', 'controller_node', 'controller_node', 'control.yaml'),
    ('erdem_treadmill_control', 'safety_supervisor', 'safety_supervisor', 'control.yaml'),
]
ROBOT_CONFIG = {'estimator.yaml': 'estimator_robot.yaml', 'control.yaml': 'control_robot.yaml'}
TELEOP = '["/j100_0948/joy_teleop/cmd_vel","/j100_0948/twist_marker_server/cmd_vel","/j100_0948/rc_teleop/cmd_vel"]'
ROBOT_ARGS = {  # as control_robot.launch.py / estimator_robot.launch.py set them
    'controller_node': ['-p', f'teleop_topics:={TELEOP}', '-p', 'platform_estop_topic:=/j100_0948/platform/emergency_stop'],
    'safety_supervisor': ['-p', f'teleop_topics:={TELEOP}', '-p', 'imu_topic:=/j100_0948/sensors/imu_0/data',
                          '-p', 'robot_ns:=j100_0948', '-p', 'platform_estop_topic:=/j100_0948/platform/emergency_stop'],
    'lidar_localizer': ['-p', 'robot_ns:=j100_0948'],
    'treadmill_ekf': ['-p', 'robot_ns:=j100_0948'],
}
FORBIDDEN_TOPIC = re.compile(r'^/treadmill/(state|cmd_(?!vel_raw$)|gz/)|ftms|fitness', re.I)
FORBIDDEN_TYPE = re.compile(r'TreadmillState|ftms', re.I)


@pytest.fixture(scope='module', params=['sim', 'robot'])
def graph(request):
    robot = request.param == 'robot'
    env = dict(os.environ, ROS_DOMAIN_ID=str(random.randint(150, 200)), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    env.pop('ZENOH_CONFIG_OVERRIDE', None)
    os.environ.update(env)
    procs = []
    for pkg, exe, name, cfg in NODES:
        share = os.path.join(get_package_share_directory(pkg), 'config')
        files = [cfg] + ([ROBOT_CONFIG[cfg]] if robot else [])
        args = [a for f in files for a in ('--params-file', os.path.join(share, f))]
        if robot:
            args += ROBOT_ARGS[name] + ['-p', 'use_sim_time:=false']
        else:
            args += ['-p', 'teleop_topics:=["/j100_0000/joy_teleop/cmd_vel"]' if exe == 'controller_node' else 'use_sim_time:=false']
        procs.append(subprocess.Popen(
            [os.path.join(get_package_prefix(pkg), 'lib', pkg, exe), '--ros-args'] + args,
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT))
    rclpy.init()
    node = rclpy.create_node('belt_guard_probe')
    subs = {}
    end = time.time() + 15.0
    while time.time() < end and len(subs) < len(NODES):
        rclpy.spin_once(node, timeout_sec=0.2)
        for _, _, name, _ in NODES:
            try:
                s = node.get_subscriber_names_and_types_by_node(name, '/')
            except Exception:           # node not discovered yet
                continue
            if s:
                subs[name] = s
    time.sleep(1.0)                     # all nodes seen: read the full lists once more (late subscriptions)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
    for name in list(subs):
        subs[name] = node.get_subscriber_names_and_types_by_node(name, '/')
    yield subs, procs
    for p in procs:
        p.terminate()
        p.wait(timeout=5)
    node.destroy_node()
    rclpy.shutdown()


def test_all_nodes_seen(graph):
    subs, procs = graph
    assert all(p.poll() is None for p in procs), 'a node died at start'
    print({k: [t for t, _ in v] for k, v in subs.items()})
    assert set(subs) == {n for _, _, n, _ in NODES}, f'nodes not discovered: {set(n for _, _, n, _ in NODES) - set(subs)}'


@pytest.mark.parametrize('name', [n for _, _, n, _ in NODES])
def test_no_belt_subscription(graph, name):
    subs, _ = graph
    for topic, types in subs.get(name, []):
        assert not FORBIDDEN_TOPIC.search(topic), f'{name} subscribes to {topic}: belt data must not be an input'
        for t in types:
            assert not FORBIDDEN_TYPE.search(t), f'{name} subscribes to {topic} of type {t}: belt data must not be an input'


def test_probe_detects_a_violation():
    """The patterns catch what they are meant to catch (a node subscribing to the FTMS / sim belt topics)."""
    for bad in ('/treadmill/state', '/treadmill/cmd_speed', '/treadmill/cmd_incline', '/treadmill/gz/belt_speed',
                '/treadmill/ftms_raw'):
        assert FORBIDDEN_TOPIC.search(bad)
    assert not FORBIDDEN_TOPIC.search('/treadmill/cmd_vel_raw')
    assert FORBIDDEN_TYPE.search('erdem_treadmill_msgs/msg/TreadmillState')
