"""Treadmill lab in Gazebo Harmonic, with the simulated Jackal on the belt.

Does not use clearpath_gz/simulation.launch.py: its gz_sim.launch.py forces the world to
<world>.sdf from its own resource path and overwrites GZ_SIM_RESOURCE_PATH. Instead we start
Gazebo ourselves and reuse the generated platform/sensor services of the Clearpath setup path.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from erdem_treadmill_description.treadmill_model import write_model
from erdem_treadmill_sim import clearpath_setup

WORLD_NAME = 'lab_treadmill'
NAMESPACE = 'j100_0000'
MODEL_CACHE = os.path.expanduser('~/.cache/erdem_treadmill/models')


def _bool(context, name):
    return LaunchConfiguration(name).perform(context).lower() == 'true'


def launch_setup(context):
    sim = get_package_share_directory('erdem_treadmill_sim')
    desc = get_package_share_directory('erdem_treadmill_description')
    clearpath_gz = get_package_share_directory('clearpath_gz')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gui, robot = _bool(context, 'gui'), _bool(context, 'robot')
    setup_path = os.path.expanduser(LaunchConfiguration('setup_path').perform(context))
    use_sim_time = {'use_sim_time': True}

    # Treadmill model from the YAML, every launch (the YAML is the source of truth)
    write_model(os.path.join(desc, 'config', 'treadmill.yaml'), MODEL_CACHE)

    # Same resource path idea as clearpath_gz: all sourced ROS packages so package:// and
    # model:// URIs resolve, plus our regenerated treadmill model first.
    ros_shares = [os.path.join(p, 'share') for p in os.environ['AMENT_PREFIX_PATH'].split(':')]
    resource_path = ':'.join(
        [MODEL_CACHE, os.path.join(sim, 'worlds'), os.path.join(clearpath_gz, 'meshes')]
        + ros_shares)

    world_file = os.path.join(sim, 'worlds', 'lab_treadmill.sdf')
    gz_args = f'{world_file} -r -v 2'
    if gui:
        gui_config = os.path.join(clearpath_gz, 'config', 'gui.config')
        with open(gui_config) as f:
            content = f.read().replace(
                '<plugin filename="Teleop">',
                f'<plugin filename="Teleop">\n    <topic>/{NAMESPACE}/cmd_vel</topic>')
        tmp = tempfile.NamedTemporaryFile(suffix='.config', delete=False, mode='w')
        tmp.write(content)
        tmp.close()
        gz_args += f' --gui-config {tmp.name}'
    else:
        gz_args += ' -s --headless-rendering'

    actions = [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments=[('gz_args', gz_args)]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='treadmill_bridge',
             parameters=[{'config_file': os.path.join(sim, 'config', 'treadmill_bridge.yaml'),
                          **use_sim_time}], output='screen'),
        Node(package='erdem_treadmill_sim', executable='treadmill_interface',
             name='treadmill_interface', parameters=[use_sim_time], output='screen'),
    ]

    if robot:
        robot_sdf = clearpath_setup.prepare(
            os.path.join(sim, 'config', 'clearpath', 'robot.yaml'), setup_path,
            os.path.join(sim, 'config', 'clearpath', 'xt32_override.yaml'), NAMESPACE)
        robot_name = f'{NAMESPACE}/robot'
        prefix = ['/world/', WORLD_NAME, '/model/', robot_name, '/link/base_link/sensor/']
        # Same pieces as clearpath_gz/robot_spawn.launch.py, except that the robot is spawned
        # from the SDF built in clearpath_setup (lidar housing hidden from the lidar) instead
        # of from /robot_description.
        actions += [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(setup_path, 'platform/launch/platform-service.launch.py')),
                launch_arguments=[('prefix', prefix)]),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(setup_path, 'sensors/launch/sensors-service.launch.py')),
                launch_arguments=[('prefix', prefix)]),
            Node(package='ros_gz_sim', executable='create', namespace=NAMESPACE, output='screen',
                 arguments=['-name', robot_name, '-file', robot_sdf,
                            '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                            '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')]),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory('clearpath_viz'), 'launch',
                                 'view_robot.launch.py')),
                launch_arguments=[('namespace', NAMESPACE), ('use_sim_time', 'true')],
                condition=IfCondition(LaunchConfiguration('rviz'))),
            # clearpath_generator_gz has no bridge for the Hesai: bridge its cloud ourselves
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='lidar3d_0_bridge',
                 arguments=[f'/{NAMESPACE}/sensors/lidar3d_0/scan/points'
                            '@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'],
                 remappings=[(f'/{NAMESPACE}/sensors/lidar3d_0/scan/points',
                              f'/{NAMESPACE}/sensors/lidar3d_0/points')],
                 parameters=[use_sim_time], output='screen'),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false'],
                              description='Gazebo GUI; false = headless server'),
        DeclareLaunchArgument('robot', default_value='true', choices=['true', 'false'],
                              description='Spawn the Jackal on the belt'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('setup_path', default_value=os.path.expanduser(
            '~/clearpath_sim_treadmill/'), description='Generated Clearpath setup path'),
        DeclareLaunchArgument('x', default_value='0.0', description='robot x on the belt [m]'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.25',
                              description='belt surface 0.16 + drop height'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='0 = facing the console'),
        OpaqueFunction(function=launch_setup),
    ])
