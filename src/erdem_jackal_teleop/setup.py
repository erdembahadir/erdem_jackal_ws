from setuptools import find_packages, setup

package_name = 'erdem_jackal_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='erdem',
    maintainer_email='erdembahadirr@gmail.com',
    description='Arrow-key teleop for the real Jackal',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'keyboard_teleop = erdem_jackal_teleop.keyboard_teleop:main',
        ],
    },
)
