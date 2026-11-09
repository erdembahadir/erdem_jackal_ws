"""Controller + safety supervisor on the real robot j100_0948 (real topics, real clock).  Starts DISENGAGED; engage only
from station_keeping_console (e).  Output: /<robot_ns>/cmd_vel = the robot's twist_mux 'external' input (priority 1, the
lowest; joy 10 / interactive marker 8 / rc 12 override it, timeout 0.5 s).

  ros2 launch erdem_treadmill_control control_robot.launch.py
  sim validation (docs/BRINGUP.md): ... robot_ns:=j100_0000 use_sim_time:=true estop_request_topic:=/sim_validation/estop_request

Parameters: config/control.yaml, then config/control_robot.yaml (fault_mode walk, fault limits), then the profile
config/profiles/<profile>.yaml (gains and normal-operation limits):
  profile:=tuned     (default) Ms-tuned gains (treadmill_matlab design/pid_tuning_amax), v 1.0 m/s, a 1.9 m/s^2
  profile:=baseline  the robot PID until 9 Nov (pole placement) and the old limits v 0.7 m/s, a 0.5 m/s^2
"""
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    share = get_package_share_directory('erdem_treadmill_control')
    cfgs = [os.path.join(share, 'config', 'control.yaml'), os.path.join(share, 'config', 'control_robot.yaml'),
            os.path.join(share, 'config', 'profiles', arg('profile') + '.yaml')]
    ns = arg('robot_ns')
    common = {'use_sim_time': arg('use_sim_time').lower() == 'true'}
    # teleop inputs of the robot's twist_mux (all above the controller's priority): any message disengages the controller and
    # ends a supervisor fault walk
    teleop = [f'/{ns}/{t}/cmd_vel' for t in ('joy_teleop', 'twist_marker_server', 'rc_teleop')]
    ctrl = dict(common, controller='pid', engage_on_start=False, teleop_topics=teleop)
    sup = dict(common, robot_ns=ns, teleop_topics=teleop, imu_topic=f'/{ns}/sensors/imu_0/data')
    remap = [('/treadmill/estop_request', arg('estop_request_topic'))]
    estop = {'platform_estop_topic': f'/{ns}/platform/emergency_stop' if arg('estop_gate').lower() == 'true' else ''}
    return [
        Node(package='erdem_treadmill_control', executable='controller_node', name='controller_node',
             parameters=cfgs + [ctrl, estop], output='screen'),
        Node(package='erdem_treadmill_control', executable='safety_supervisor', name='safety_supervisor',
             parameters=cfgs + [sup, estop], remappings=remap, output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='j100_0948'),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('profile', default_value='tuned', choices=['tuned', 'baseline'],
                              description='gains + normal-operation limits (config/profiles/); baseline = robot PID until 9 Nov'),
        DeclareLaunchArgument('estop_request_topic', default_value='/treadmill/estop_request',
                              description='sim validation: point it elsewhere so the simulated belt keeps running like the real '
                                          'one (nothing on the robot can stop the real belt)'),
        DeclareLaunchArgument('estop_gate', default_value='true', choices=['true', 'false'],
                              description='false only for the sim before/after comparison (analysis/robot_bringup/validate_estop.py): '
                                          'the controller and the supervisor ignore the robot e-stop'),
        OpaqueFunction(function=launch_setup),
    ])
