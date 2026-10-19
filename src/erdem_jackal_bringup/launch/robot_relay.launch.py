"""Robot-side relay for low-bandwidth viewing. Run this ON the robot.

Reads the full-rate sensor topics locally and republishes small versions under
/<namespace>/erdem/...:
  camera/image, camera/image/compressed   640x360, 10 Hz, JPEG
  scan                                    2D LaserScan from the XT32 cloud
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def launch_setup(context):
    ns = LaunchConfiguration('namespace').perform(context).strip('/')
    rate = float(LaunchConfiguration('camera_rate').perform(context))
    quality = int(LaunchConfiguration('jpeg_quality').perform(context))
    node_ns = f'/{ns}/erdem'
    sensors = f'/{ns}/sensors'

    throttled = f'{node_ns}/camera/image_throttled'
    out_image = f'{node_ns}/camera/image'

    # Raw 1280x720 -> throttle to `rate` Hz -> resize to 640x360. resize_node
    # publishes the raw and the JPEG ("compressed") topic through image_transport.
    # The standalone throttle executable takes its mode on the command line
    # (messages <input> <rate> <output>); it ignores parameters.
    camera_throttle = Node(
        package='topic_tools', executable='throttle', name='camera_throttle',
        namespace=node_ns, output='screen',
        arguments=['messages', f'{sensors}/camera_0/color/image', str(rate), throttled])

    camera_resize = Node(
        package='image_proc', executable='resize_node', name='camera_resize',
        namespace=node_ns, output='screen',
        parameters=[{
            'use_scale': True,
            'scale_height': 0.5,
            'scale_width': 0.5,
            # image_transport names this parameter after the output topic,
            # relative to the node namespace.
            '.camera.image.compressed.jpeg_quality': quality,
        }],
        remappings=[
            ('image/image_raw', throttled),
            ('image/camera_info', f'{sensors}/camera_0/color/camera_info'),
            ('resize/image_raw', out_image),
            ('resize/camera_info', f'{node_ns}/camera/camera_info'),
        ])

    # The XT32 cloud is in lidar3d_0_laser_link (0.344 m above base_link). Ground
    # is 0.063 m below base_link (wheel centre 0.035 m up, wheel radius 0.098 m),
    # so the 0.1 .. 1.0 m band above ground is z = 0.04 .. 0.94 in base_link.
    scan = Node(
        package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
        name='lidar_scan', namespace=node_ns, output='screen',
        parameters=[{
            'target_frame': 'base_link',
            'transform_tolerance': 0.1,
            'min_height': 0.04,
            'max_height': 0.94,
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            'angle_increment': 0.0087,
            'scan_time': 0.1,
            'range_min': 0.3,
            'range_max': 30.0,
            'use_inf': True,
        }],
        remappings=[
            ('cloud_in', f'{sensors}/lidar3d_0/points'),
            ('scan', f'{node_ns}/scan'),
            # TF is published under the robot namespace, not under /erdem.
            ('/tf', f'/{ns}/tf'),
            ('/tf_static', f'/{ns}/tf_static'),
        ])

    return [camera_throttle, camera_resize, scan]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='j100_0948',
                              description='Robot namespace'),
        DeclareLaunchArgument('camera_rate', default_value='10.0',
                              description='Camera output rate in Hz'),
        DeclareLaunchArgument('jpeg_quality', default_value='50',
                              description='JPEG quality of the compressed image'),
        OpaqueFunction(function=launch_setup),
    ])
