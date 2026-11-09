"""Treadmill lab in Gazebo Harmonic, with the simulated Jackal on the belt.

Does not use clearpath_gz/simulation.launch.py: its gz_sim.launch.py forces the world to
<world>.sdf from its own resource path and overwrites GZ_SIM_RESOURCE_PATH. Instead we start
Gazebo ourselves and reuse the generated platform/sensor services of the Clearpath setup path.
"""
import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace

from erdem_treadmill_description.treadmill_model import write_model
from erdem_treadmill_sim import clearpath_setup
from erdem_treadmill_sim.sim_processes import running_sim, SIM_DOMAIN

from erdem_treadmill_tools.sim_env import require_sim_env  # noqa: E402

require_sim_env('sim.launch.py')   # never against the robot: sim_mode environment only

WORLD_NAME = 'lab_treadmill'
NAMESPACE = 'j100_0000'
MODEL_CACHE = os.path.expanduser('~/.cache/erdem_treadmill/models')


TF_REMAP = [('/tf', f'/{NAMESPACE}/tf'), ('/tf_static', f'/{NAMESPACE}/tf_static')]

# Visualize Lidar has no option for a default topic (pick it in the plugin's list); the marker node
# below draws the cloud without interaction.
VISUALIZE_LIDAR_PLUGIN = '''
<plugin filename="VisualizeLidar" name="Visualize Lidar">
  <gz-gui>
    <title>Visualize lidar (pick /j100_0000/sensors/lidar3d_0/scan)</title>
    <property type="bool" key="showTitleBar">true</property>
    <property type="string" key="state">floating</property>
    <property type="double" key="width">300</property>
    <property type="double" key="height">250</property>
    <property type="double" key="x">10</property>
    <property type="double" key="y">60</property>
  </gz-gui>
</plugin>
'''


def _bool(context, name):
    return LaunchConfiguration(name).perform(context).lower() == 'true'


def launch_setup(context):
    # one sim per ROS domain: a second one would mix topics, TF and the gz world with the first
    other = running_sim(SIM_DOMAIN)
    if other:
        raise RuntimeError(
            f'another erdem_treadmill sim is already running in ROS domain {SIM_DOMAIN} '
            f'(pid {", ".join(str(p) for p, _ in other[:5])}). Stop it first: ros2 run erdem_treadmill_sim sim_kill')
    sim = get_package_share_directory('erdem_treadmill_sim')
    desc = get_package_share_directory('erdem_treadmill_description')
    clearpath_gz = get_package_share_directory('clearpath_gz')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gui, robot = _bool(context, 'gui'), _bool(context, 'robot')
    estimator = _bool(context, 'estimator') and _bool(context, 'robot')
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
        if robot:
            content = content.rstrip('\n') + VISUALIZE_LIDAR_PLUGIN
        tmp = tempfile.NamedTemporaryFile(suffix='.config', delete=False, mode='w')
        tmp.write(content)
        tmp.close()
        gz_args += f' --gui-config {tmp.name}'
    else:
        gz_args += ' -s --headless-rendering'

    # lidar rendering on the NVIDIA GPU (PRIME render offload; EGL restricted to the NVIDIA vendor for the headless
    # server). 'auto' = use it when the driver is installed; 'default' = whatever the system picks (Mesa / iGPU)
    gpu = LaunchConfiguration('render_gpu').perform(context)
    nvidia_egl = '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'
    use_nvidia = gpu == 'nvidia' or (gpu == 'auto' and os.path.exists(nvidia_egl) and os.path.exists('/dev/nvidia0'))
    gpu_env = [SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
               SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia'),
               SetEnvironmentVariable('__EGL_VENDOR_LIBRARY_FILENAMES', nvidia_egl)] if use_nvidia else []

    # the sim is isolated from the network (and from the real robot's domain 0 / zenoh setup); same values as the sim_mode alias
    sim_env = [SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
               SetEnvironmentVariable('ROS_DOMAIN_ID', SIM_DOMAIN)]

    actions = sim_env + gpu_env + [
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
             name='treadmill_interface', output='screen',
             parameters=[use_sim_time, {'belt_ramp': float(LaunchConfiguration('belt_ramp').perform(context) or -1.0)}]),
    ]

    if robot:
        noise_arg = LaunchConfiguration('noise').perform(context)
        use_noise = (noise_arg == 'true') or (noise_arg == 'auto' and estimator)
        robot_sdf = clearpath_setup.prepare(
            os.path.join(sim, 'config', 'clearpath', 'robot.yaml'), setup_path,
            os.path.join(sim, 'config', 'clearpath', 'xt32_override.yaml'), NAMESPACE,
            os.path.join(sim, 'config', 'sim_noise.yaml') if use_noise else None)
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
            # clearpath_generator_gz has no bridge for the Hesai: bridge its cloud ourselves
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='lidar3d_0_bridge',
                 arguments=[f'/{NAMESPACE}/sensors/lidar3d_0/scan/points'
                            '@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'],
                 remappings=[(f'/{NAMESPACE}/sensors/lidar3d_0/scan/points',
                              f'/{NAMESPACE}/sensors/lidar3d_0/points')],
                 parameters=[use_sim_time], output='screen'),
            # loud error when no scan arrives within 15 s of the sim clock starting (startup problems, leftovers)
            Node(package='erdem_treadmill_sim', executable='lidar_watchdog', name='lidar_watchdog',
                 parameters=[{'topic': f'/{NAMESPACE}/sensors/lidar3d_0/points', 'timeout': 15.0}], output='screen'),
        ]

        if gui:
            actions.append(Node(package='erdem_treadmill_sim', executable='gz_lidar_points',
                                name='gz_lidar_points', output='screen'))
        # with the estimator running, ground truth goes to its own frame so both can be shown
        actions.append(Node(
            package='erdem_treadmill_sim', executable='treadmill_tf', name='treadmill_tf',
            parameters=[use_sim_time, {'gt_child_frame': 'base_link_gt' if estimator else ''}],
            remappings=TF_REMAP, output='screen',
            condition=IfCondition(LaunchConfiguration('treadmill_tf'))))
        if estimator:
            with open(os.path.join(sim, 'config', 'sim_noise.yaml')) as f:
                wheel_sigma = yaml.safe_load(f)['wheel']['velocity_stddev']
            actions.append(Node(package='erdem_treadmill_sim', executable='sim_wheel_noise',
                                name='sim_wheel_noise', output='screen',
                                parameters=[use_sim_time, {'velocity_stddev': wheel_sigma}]))
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('erdem_treadmill_estimator'), 'launch', 'estimator.launch.py')),
                launch_arguments=[
                    ('robot_ns', NAMESPACE), ('use_sim_time', 'true'),
                    ('joint_states_topic', 'platform/joint_states_noisy'), ('scan_reliable', 'true'),
                    ('auto_capture_delay', '8.0' if _bool(context, 'auto_capture') else '-1.0')]))
            if _bool(context, 'control'):
                actions.append(Node(package='erdem_treadmill_sim', executable='oracle_estimate',
                                    name='oracle_estimate', parameters=[use_sim_time], output='screen'))
                actions.append(IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(
                        get_package_share_directory('erdem_treadmill_control'), 'launch', 'control.launch.py')),
                    launch_arguments=[('robot_ns', NAMESPACE), ('use_sim_time', 'true'),
                                      ('controller', LaunchConfiguration('controller')),
                                      ('engage_on_start', 'true')]))

    # moving stripes on the belt (GUI only: visual-only models that no sensor renders)
    stripes = LaunchConfiguration('belt_stripes').perform(context)
    if stripes == 'true' or (stripes == 'auto' and gui):
        actions.append(Node(package='erdem_treadmill_sim', executable='belt_stripes', name='belt_stripes',
                            parameters=[use_sim_time], output='screen'))

    # RViz: treadmill markers + deck TF, and RViz itself inside the robot namespace like
    # erdem_jackal_bringup/view_robot.launch.py (relative topics resolve to /<ns>/...)
    actions.append(Node(
        package='erdem_treadmill_sim', executable='treadmill_viz', name='treadmill_viz',
        parameters=[use_sim_time, {'ghost_frame': 'base_link_gt' if estimator else ''}],
        remappings=TF_REMAP, output='screen',
        condition=IfCondition(LaunchConfiguration('rviz'))))
    actions.append(GroupAction([
        PushRosNamespace(NAMESPACE),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', os.path.join(sim, 'rviz', 'treadmill.rviz')],
             parameters=[use_sim_time], remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])],
        condition=IfCondition(LaunchConfiguration('rviz'))))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false'],
                              description='Gazebo GUI; false = headless server'),
        DeclareLaunchArgument('render_gpu', default_value='auto', choices=['auto', 'nvidia', 'default'],
                              description='GPU that renders the lidar: nvidia (PRIME offload), default (system '
                                          'choice, Mesa/iGPU) or auto (nvidia when the driver is installed)'),
        DeclareLaunchArgument('robot', default_value='true', choices=['true', 'false'],
                              description='Spawn the Jackal on the belt'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='RViz with erdem_treadmill_sim/rviz/treadmill.rviz'),
        DeclareLaunchArgument('estimator', default_value='false', choices=['true', 'false'],
                              description='run the lidar localizer + EKF (with sensor noise); ground truth '
                                          'moves to the frame base_link_gt'),
        DeclareLaunchArgument('control', default_value='false', choices=['true', 'false'],
                              description='run the controller + safety supervisor (needs estimator:=true); '
                                          'the supervisor drives /j100_0000/cmd_vel'),
        DeclareLaunchArgument('controller', default_value='pid', choices=['pid', 'ff_only']),
        DeclareLaunchArgument('noise', default_value='auto', choices=['auto', 'true', 'false'],
                              description='sensor noise from config/sim_noise.yaml (auto = same as estimator)'),
        DeclareLaunchArgument('auto_capture', default_value='true', choices=['true', 'false'],
                              description='estimator: capture the reference automatically after a few seconds'),
        DeclareLaunchArgument('belt_stripes', default_value='auto', choices=['auto', 'true', 'false'],
                              description='moving stripes on the belt (visual only, invisible to all sensors); auto = with the GUI'),
        DeclareLaunchArgument('treadmill_tf', default_value='true', choices=['true', 'false'],
                              description='ground-truth TF treadmill -> odom (disable when an '
                                          'estimator publishes it)'),
        DeclareLaunchArgument('setup_path', default_value=os.path.expanduser(
            '~/clearpath_sim_treadmill/'), description='Generated Clearpath setup path'),
        DeclareLaunchArgument('belt_ramp', default_value='',
                              description='belt acceleration / deceleration [m/s^2]; empty = treadmill.yaml speed.ramp (0.2, measured); '
                                          '0.5 = the sim value before 6 Nov 2026'),
        DeclareLaunchArgument('x', default_value='0.0', description='robot x on the belt [m]'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.25',
                              description='belt surface 0.16 + drop height'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='0 = facing the console'),
        OpaqueFunction(function=launch_setup),
    ])
