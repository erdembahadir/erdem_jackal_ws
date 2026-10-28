"""Lidar localizer + EKF on the real robot j100_0948 (nothing commands the robot, no tf output).  Live it publishes
/treadmill/estimate, the controller's input (control_robot.launch.py), and logs the per-scan latency (latency_log:=true,
erdem_treadmill_tools latency_monitor: CSV in ~/erdem_jackal_data/estimator, a summary line every 10 s with the ZED state).

  live, on the robot:   ros2 launch erdem_treadmill_estimator estimator_robot.launch.py [record:=true] [latency_log:=false] [viz:=true]
  offline, on a bag:    ros2 launch erdem_treadmill_estimator estimator_robot.launch.py bag:=~/erdem_jackal_data/bags/<bag> [rate:=1.0]

Parameters: config/estimator.yaml, then config/estimator_robot.yaml (real topics, extrinsics from the real robot.yaml).
Offline: plays only the sensor topics of the bag with --clock (use_sim_time) and captures the reference auto_capture_delay
seconds after the first scan (robot assumed at rest then; the capture is refused otherwise).  record:=true writes the
estimator outputs to ~/erdem_jackal_data/bags/estimator_<time>.  Offline runs should be started in a private domain
(ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, no zenoh) so the replayed clock never reaches the robot's graph.
"""
import datetime
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SENSOR_TOPICS = ['sensors/lidar3d_0/points', 'sensors/imu_0/data', 'platform/joint_states', 'tf', 'tf_static']
OUTPUT_TOPICS = ['/treadmill/estimate', '/treadmill/lidar_pose', '/treadmill/lidar_rejects', '/treadmill/reference_cloud']


def launch_setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    ns = arg('robot_ns')
    share = get_package_share_directory('erdem_treadmill_estimator')
    cfgs = [os.path.join(share, 'config', 'estimator.yaml'), os.path.join(share, 'config', 'estimator_robot.yaml')]
    bag = os.path.expanduser(arg('bag'))
    offline = bool(bag)
    common = {'use_sim_time': offline, 'robot_ns': ns}
    loc = dict(common)
    ref = os.path.expanduser(arg('reference_file') or '~/erdem_jackal_data/estimator/treadmill_reference.pcd')
    os.makedirs(os.path.dirname(ref), exist_ok=True)
    loc['reference_file'] = ref
    delay = float(arg('auto_capture_delay'))
    if delay >= 0:
        loc['auto_capture_delay'] = delay
    tf_remap = [('/tf', f'/{ns}/tf'), ('/tf_static', f'/{ns}/tf_static')]
    actions = [
        Node(package='erdem_treadmill_estimator', executable='lidar_localizer', name='lidar_localizer',
             parameters=cfgs + [loc], output='screen'),
        Node(package='erdem_treadmill_estimator', executable='treadmill_ekf', name='treadmill_ekf',
             parameters=cfgs + [common], remappings=tf_remap, output='screen'),
    ]
    if arg('record').lower() == 'true':
        out = os.path.expanduser(f'~/erdem_jackal_data/bags/estimator_{datetime.datetime.now():%Y%m%d_%H%M%S}')
        actions.append(ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', out, '--topics'] + OUTPUT_TOPICS
                                      + ([] if offline else [f'/{ns}/{t}' for t in SENSOR_TOPICS]) + (['/clock'] if offline else []),
                                      output='screen'))
    if not offline and arg('latency_log').lower() == 'true':
        actions.append(Node(package='erdem_treadmill_tools', executable='latency_monitor', name='latency_monitor',
                            parameters=[{'robot_ns': ns}], output='screen'))
    if not offline and arg('viz').lower() == 'true':
        actions.append(Node(package='erdem_treadmill_tools', executable='viz_relay', name='viz_relay',
                            parameters=[{'robot_ns': ns}], output='screen'))
    if offline:
        play = ['ros2', 'bag', 'play', bag, '--clock', '100', '--rate', arg('rate'), '--topics'] + [f'/{ns}/{t}' for t in SENSOR_TOPICS]
        actions.append(TimerAction(period=3.0, actions=[ExecuteProcess(cmd=play, output='screen')]))   # nodes subscribed first
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='j100_0948'),
        DeclareLaunchArgument('bag', default_value='', description='offline: bag directory to play (empty = live sensors)'),
        DeclareLaunchArgument('rate', default_value='1.0', description='offline play rate'),
        DeclareLaunchArgument('auto_capture_delay', default_value='2.0',
                              description='capture the reference this many seconds after the first scan; <0 = only via service'),
        DeclareLaunchArgument('reference_file', default_value=''),
        DeclareLaunchArgument('latency_log', default_value='true', choices=['true', 'false'],
                              description='live: per-scan latency CSV + 10 s summary (erdem_treadmill_tools latency_monitor)'),
        DeclareLaunchArgument('viz', default_value='false', choices=['true', 'false'],
                              description='live: viz_relay (erdem_treadmill_tools) for RViz on the PC, ~0.1 MB/s, own viz/ TF branch only'),
        DeclareLaunchArgument('record', default_value='false', description='record the estimator outputs to ~/erdem_jackal_data/bags'),
        OpaqueFunction(function=launch_setup),
    ])
