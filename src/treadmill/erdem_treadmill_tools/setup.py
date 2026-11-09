from setuptools import find_packages, setup

package_name = 'erdem_treadmill_tools'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/rviz', ['rviz/treadmill_robot.rviz']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='erdem',
    maintainer_email='erdembahadirr@gmail.com',
    description='Operator tools for the treadmill',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'keyboard_belt = erdem_treadmill_tools.keyboard_belt:main',
            'station_keeping_console = erdem_treadmill_tools.station_keeping_console:main',
            'sysid = erdem_treadmill_tools.sysid:main',
            'deadband_ramp = erdem_treadmill_tools.deadband_ramp:main',
            'bag2csv = erdem_treadmill_tools.bag2csv:main',
            'record_b = erdem_treadmill_tools.record_b:main',
            'run_recorder = erdem_treadmill_tools.run_recorder:main',
            'latency_monitor = erdem_treadmill_tools.latency_monitor:main',
            'viz_relay = erdem_treadmill_tools.viz_relay:main',
            'protocol_steps = erdem_treadmill_tools.protocol_steps:main',
            'protocol_metrics = erdem_treadmill_tools.protocol_metrics:main',
            'belt_video = erdem_treadmill_tools.belt_video:main',
        ],
    },
)
