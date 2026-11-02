from glob import glob

from setuptools import find_packages, setup

package_name = 'erdem_treadmill_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/clearpath', glob('config/clearpath/*.yaml')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='erdem',
    maintainer_email='erdembahadirr@gmail.com',
    description='Gazebo Harmonic simulation of the lab treadmill with a Clearpath Jackal',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'treadmill_interface = erdem_treadmill_sim.treadmill_interface:main',
            'verify_treadmill = erdem_treadmill_sim.verify:main',
            'treadmill_tf = erdem_treadmill_sim.treadmill_tf:main',
            'treadmill_viz = erdem_treadmill_sim.treadmill_viz:main',
            'belt_stripes = erdem_treadmill_sim.belt_stripes:main',
            'sim_kill = erdem_treadmill_sim.sim_processes:main',
            'lidar_watchdog = erdem_treadmill_sim.lidar_watchdog:main',
            'gz_lidar_points = erdem_treadmill_sim.gz_lidar_points:main',
            'sim_wheel_noise = erdem_treadmill_sim.sim_wheel_noise:main',
            'eval_stage2 = erdem_treadmill_sim.eval_stage2:main',
            'oracle_estimate = erdem_treadmill_sim.oracle_estimate:main',
            'eval_stage3 = erdem_treadmill_sim.eval_stage3:main',
        ],
    },
)
