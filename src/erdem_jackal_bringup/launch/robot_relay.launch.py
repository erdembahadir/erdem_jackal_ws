"""Robot-side relay for low-bandwidth viewing. Run this ON the robot.

Reads the full-rate sensor topics locally and republishes small versions under
/<namespace>/erdem/...:
  camera/image, camera/image/compressed   640x360, 10 Hz, JPEG (from the ZED
                                          compressed stream, never the raw one)
  scan                                    2D LaserScan from the XT32 cloud
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def launch_setup(context):
    ns = LaunchConfiguration('namespace').perform(context).strip('/')
    rate = float(LaunchConfiguration('camera_rate').perform(context))
    quality = int(LaunchConfiguration('jpeg_quality').perform(context))
    node_ns = f'/{ns}/erdem'
    sensors = f'/{ns}/sensors'

    # image_transport takes the transport input name as given ('in') and finds
    # camera_info next to the image topic, so the intermediate topics are named
    # to match: <ns>/in/compressed, and <ns>/camera_src/{image,camera_info}.
    cam_in = f'{node_ns}/in'
    cam_raw = f'{node_ns}/camera_src/image'
    out_image = f'{node_ns}/camera/image'
    ipc = [{'use_intra_process_comms': True}]

    # Nothing subscribes to the ZED raw image (subscribing to it crashed the ZED
    # driver). Chain, all in one container:
    #   ZED color/image/compressed (30 Hz JPEG)
    #   -> throttle to `rate` Hz (small messages, before decoding)
    #   -> image_transport Republisher: compressed -> raw
    #   -> image_proc resize to 640x360 -> JPEG on out_image/compressed
    # The decoded raw image only goes from Republisher to resize.
    camera_container = ComposableNodeContainer(
        name='camera_container', namespace=node_ns,
        package='rclcpp_components', executable='component_container',
        output='screen',
        composable_node_descriptions=[
            ComposableNode(
                package='topic_tools', plugin='topic_tools::ThrottleNode',
                name='camera_throttle', namespace=node_ns,
                parameters=[{
                    'input_topic': f'{sensors}/camera_0/color/image/compressed',
                    'output_topic': f'{cam_in}/compressed',
                    'throttle_type': 'messages',
                    'msgs_per_sec': rate,
                }],
                extra_arguments=ipc),
            ComposableNode(
                package='topic_tools', plugin='topic_tools::RelayNode',
                name='camera_info_relay', namespace=node_ns,
                parameters=[{
                    'input_topic': f'{sensors}/camera_0/color/camera_info',
                    'output_topic': f'{node_ns}/camera_src/camera_info',
                }],
                extra_arguments=ipc),
            ComposableNode(
                package='image_transport', plugin='image_transport::Republisher',
                name='camera_decode', namespace=node_ns,
                parameters=[{'in_transport': 'compressed', 'out_transport': 'raw'}],
                remappings=[('out', cam_raw)],
                extra_arguments=ipc),
            ComposableNode(
                package='image_proc', plugin='image_proc::ResizeNode',
                name='camera_resize', namespace=node_ns,
                parameters=[{
                    'use_scale': True,
                    'scale_height': 0.5,
                    'scale_width': 0.5,
                    # image_transport names this parameter after the output
                    # topic, relative to the node namespace.
                    '.camera.image.compressed.jpeg_quality': quality,
                }],
                remappings=[
                    ('image/image_raw', cam_raw),
                    ('resize/image_raw', out_image),
                ],
                extra_arguments=ipc),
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

    return [camera_container, scan]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='j100_0948',
                              description='Robot namespace'),
        DeclareLaunchArgument('camera_rate', default_value='11.0',
                              description='Throttle rate in Hz. The throttle keeps whole frames, '
                                          'so 11 on the 30 Hz ZED stream gives every 3rd frame (10 Hz)'),
        DeclareLaunchArgument('jpeg_quality', default_value='50',
                              description='JPEG quality of the compressed image'),
        OpaqueFunction(function=launch_setup),
    ])
