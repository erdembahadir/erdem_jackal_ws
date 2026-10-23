"""Lidar localizer + EKF. Works on the sim and on the real robot (change robot_ns / use_sim_time)."""
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    ns = LaunchConfiguration('robot_ns').perform(context)
    cfg = os.path.join(get_package_share_directory('erdem_treadmill_estimator'), 'config', 'estimator.yaml')
    sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    common = {'use_sim_time': sim_time, 'robot_ns': ns}
    loc = dict(common)
    ekf = dict(common)
    joint_topic = LaunchConfiguration('joint_states_topic').perform(context)
    if joint_topic:
        ekf['joint_states_topic'] = joint_topic
    if LaunchConfiguration('scan_reliable').perform(context).lower() == 'true':
        loc['scan_reliable'] = True
    delay = float(LaunchConfiguration('auto_capture_delay').perform(context))
    if delay >= 0:
        loc['auto_capture_delay'] = delay
    ref = LaunchConfiguration('reference_file').perform(context)
    if ref:
        loc['reference_file'] = ref
    if LaunchConfiguration('load_reference').perform(context).lower() == 'true':
        loc['load_reference_at_start'] = True
    tf_remap = [('/tf', f'/{ns}/tf'), ('/tf_static', f'/{ns}/tf_static')]
    return [
        Node(package='erdem_treadmill_estimator', executable='lidar_localizer', name='lidar_localizer',
             parameters=[cfg, loc], output='screen'),
        Node(package='erdem_treadmill_estimator', executable='treadmill_ekf', name='treadmill_ekf',
             parameters=[cfg, ekf], remappings=tf_remap, output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='j100_0000'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('joint_states_topic', default_value='',
                              description='override platform/joint_states (sim: platform/joint_states_noisy)'),
        DeclareLaunchArgument('auto_capture_delay', default_value='-1.0',
                              description='capture the reference this many seconds after the first scan; <0 = only via service'),
        DeclareLaunchArgument('scan_reliable', default_value='false',
                              description='subscribe to the cloud with reliable QoS (sim bridge); real driver: best-effort'),
        DeclareLaunchArgument('reference_file', default_value=''),
        DeclareLaunchArgument('load_reference', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
