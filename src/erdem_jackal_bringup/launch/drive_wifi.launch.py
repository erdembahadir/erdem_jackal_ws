from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')

    arg_namespace = DeclareLaunchArgument(
        'namespace',
        default_value='j100_0948',
        description='Robot namespace')

    arg_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock if true')

    arg_rviz_config = DeclareLaunchArgument(
        'rviz_config',
        default_value=PathJoinSubstitution(
            [FindPackageShare('erdem_jackal_bringup'), 'rviz', 'drive_wifi.rviz']),
        description='RViz config file. Topics in it are relative to the namespace')

    # Same pattern as clearpath_viz: push the namespace so relative topics in the
    # RViz config resolve to /<ns>/..., and remap /tf to <ns>/tf.
    group_rviz = GroupAction([
        PushRosNamespace(namespace),
        Node(package='rviz2',
             executable='rviz2',
             name='rviz2',
             arguments=['-d', LaunchConfiguration('rviz_config')],
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
             remappings=[
                 ('/tf', 'tf'),
                 ('/tf_static', 'tf_static'),
             ],
             output='screen')
    ])

    return LaunchDescription([
        arg_namespace,
        arg_use_sim_time,
        arg_rviz_config,
        group_rviz,
    ])
