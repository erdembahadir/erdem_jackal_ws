"""Controller + safety supervisor. The supervisor publishes /<robot_ns>/cmd_vel (twist_mux input with the lowest priority).
The controller starts disengaged unless engage_on_start:=true."""
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    cfg = os.path.join(get_package_share_directory('erdem_treadmill_control'), 'config', 'control.yaml')
    common = {'use_sim_time': LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'}
    ctrl = dict(common)
    ctrl['controller'] = LaunchConfiguration('controller').perform(context)
    ctrl['engage_on_start'] = LaunchConfiguration('engage_on_start').perform(context).lower() == 'true'
    ns = LaunchConfiguration('robot_ns').perform(context)
    # teleop inputs of the robot's twist_mux (higher priority than the controller): any message disengages
    ctrl['teleop_topics'] = [f'/{ns}/{t}/cmd_vel' for t in ('joy_teleop', 'twist_marker_server', 'rc_teleop')]
    sup = dict(common)
    sup['robot_ns'] = LaunchConfiguration('robot_ns').perform(context)
    return [
        Node(package='erdem_treadmill_control', executable='controller_node', name='controller_node',
             parameters=[cfg, ctrl], output='screen'),
        Node(package='erdem_treadmill_control', executable='safety_supervisor', name='safety_supervisor',
             parameters=[cfg, sup], output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='j100_0000'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('controller', default_value='pid', description='pid | ff_only'),
        DeclareLaunchArgument('engage_on_start', default_value='false',
                              description='false: the controller starts disengaged (engage with the service '
                                          '/treadmill/controller/engage); true: engaged at start (experiment runner)'),
        OpaqueFunction(function=launch_setup),
    ])
