"""FAST-LIO2 mapping with the Hesai XT32 + ZED IMU: live on the robot, or offline from a bag.

  live (robot):   ros2 launch erdem_jackal_mapping mapping.launch.py mode:=live
  offline (bag):  ros2 launch erdem_jackal_mapping mapping.launch.py mode:=bag bag:=~/bags/lab_test_xxx

Nodes: xt32_to_fastlio (point-field adapter), fast_lio, light_products (maps / trajectory files on the robot, light topics for
the PC).  live also records the raw bag to ~/erdem_jackal_data/bags/ (record:=true).  bag replays the bag on its own ROS
domain (88), so nothing is published into the robot's real topics (domain 0).
"""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NS = 'j100_0948'
# the topics of the raw bag (live recording and what a bag has to contain for offline processing)
BAG_TOPICS = [
    f'/{NS}/sensors/lidar3d_0/points',
    f'/{NS}/sensors/camera_0/imu/data',
    f'/{NS}/sensors/imu_0/data_raw',
    f'/{NS}/tf', f'/{NS}/tf_static',
    f'/{NS}/platform/odom', f'/{NS}/platform/odom/filtered',
]


def launch_setup(context):
    share = get_package_share_directory('erdem_jackal_mapping')
    mode = LaunchConfiguration('mode').perform(context)
    bag = os.path.expanduser(LaunchConfiguration('bag').perform(context))
    rate = LaunchConfiguration('rate').perform(context)
    est = LaunchConfiguration('extrinsic_est').perform(context).lower() == 'true'
    stamp = time.strftime('%Y%m%d_%H%M%S')
    out = os.path.expanduser(LaunchConfiguration('out').perform(context) or f'~/erdem_jackal_data/lab_map/{mode}_{stamp}')
    os.makedirs(out, exist_ok=True)
    sim = mode == 'bag'
    use_sim_time = {'use_sim_time': sim}
    actions = []
    if sim:
        # isolated from the robot's live topics by its own ROS domain (the zenoh key expressions contain the domain id).
        # Fast-DDS loses the 3.3 MB scans on loopback (measured: 3 of 10 scans arrive), zenoh does not.
        actions += [SetEnvironmentVariable('ROS_DOMAIN_ID', '88')]

    remaps = [('/cloud_registered', '/erdem/cloud_registered'), ('/cloud_registered_body', '/erdem/cloud_registered_body'),
              ('/cloud_effected', '/erdem/cloud_effected'), ('/Laser_map', '/erdem/laser_map'),
              ('/Odometry', '/erdem/odometry'), ('/path', '/erdem/path')]
    actions += [
        Node(package='erdem_jackal_mapping', executable='xt32_to_fastlio', name='xt32_to_fastlio', output='screen',
             parameters=[use_sim_time, {'input': f'/{NS}/sensors/lidar3d_0/points', 'output': '/erdem/lidar_fastlio'}]),
        Node(package='fast_lio', executable='fastlio_mapping', name='fastlio_mapping', output='screen', remappings=remaps,
             parameters=[os.path.join(share, 'config', 'fastlio_xt32.yaml'), use_sim_time,
                         {'common.imu_topic': LaunchConfiguration('imu_topic'), 'mapping.extrinsic_est_en': est}]),
        Node(package='erdem_jackal_mapping', executable='light_products', name='light_products', output='screen',
             parameters=[use_sim_time, {'output_dir': out,
                                        'map_leaf': float(LaunchConfiguration('map_leaf').perform(context)),
                                        'map_bw_limit': float(LaunchConfiguration('map_bw_limit').perform(context)),
                                        'scan_leaf': float(LaunchConfiguration('scan_leaf').perform(context)),
                                        'scan_rate': float(LaunchConfiguration('scan_rate').perform(context))}]),
    ]
    if mode == 'bag':
        play = ExecuteProcess(cmd=['ros2', 'bag', 'play', bag, '--clock', '--rate', rate, '--topics',
                                   f'/{NS}/sensors/lidar3d_0/points', LaunchConfiguration('imu_topic').perform(context)],
                              output='screen')
        # start the replay after the nodes are up; when it ends, give FAST-LIO 5 s to finish the queue, then shut down (files are saved)
        actions += [TimerAction(period=4.0, actions=[play]),
                    RegisterEventHandler(OnProcessExit(target_action=play, on_exit=[TimerAction(period=5.0, actions=[EmitEvent(event=Shutdown())])]))]
    elif LaunchConfiguration('record').perform(context).lower() == 'true':
        bags = os.path.expanduser('~/erdem_jackal_data/bags')       # our recordings never go to ~/bags
        os.makedirs(bags, exist_ok=True)
        actions.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', os.path.join(bags, f'lab_scan_{stamp}'), '--storage', 'mcap', '--topics'] + BAG_TOPICS,
            output='screen'))
    print(f'[mapping.launch] mode {mode}, outputs in {out}')
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='live', choices=['live', 'bag']),
        DeclareLaunchArgument('bag', default_value='', description='bag directory (mode:=bag)'),
        DeclareLaunchArgument('rate', default_value='1.0', description='bag replay rate'),
        DeclareLaunchArgument('out', default_value='', description='output directory (default ~/erdem_jackal_data/lab_map/<mode>_<time>)'),
        DeclareLaunchArgument('imu_topic', default_value=f'/{NS}/sensors/camera_0/imu/data'),
        DeclareLaunchArgument('extrinsic_est', default_value='true', description='FAST-LIO refines the lidar-IMU extrinsics online'),
        DeclareLaunchArgument('record', default_value='true', description='live: record the raw bag to ~/erdem_jackal_data/bags'),
        DeclareLaunchArgument('map_leaf', default_value='0.10', description='voxel of the map sent to the PC [m]'),
        DeclareLaunchArgument('map_bw_limit', default_value='400000.0', description='byte/s budget of the map topic'),
        DeclareLaunchArgument('scan_leaf', default_value='0.15'),
        DeclareLaunchArgument('scan_rate', default_value='3.0'),
        OpaqueFunction(function=launch_setup),
    ])
