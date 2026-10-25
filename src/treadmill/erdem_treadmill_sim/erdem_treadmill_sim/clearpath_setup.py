"""Prepare the (untracked) Clearpath setup path from the tracked robot.yaml."""
import math
import os
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
from erdem_treadmill_description.treadmill_model import LIDAR_HIDDEN_FLAG, STRIPE_FLAG
import yaml

GENERATORS = [
    ('clearpath_generator_common', 'generate_description'),
    ('clearpath_generator_common', 'generate_semantic_description'),
    ('clearpath_generator_gz', 'generate_launch'),
    ('clearpath_generator_gz', 'generate_param'),
]


def xt32_macro_attributes(override, noise=None):
    """Arguments of our hesai_lidar macro (urdf/hesai_xt32_sim.urdf.xacro)."""
    h, v, r = override['horizontal'], override['vertical'], override['range']
    samples_h = round((h['max_deg'] - h['min_deg']) / h['resolution_deg'])
    # Gazebo spreads N samples over [min, max] inclusive; stop one step short of a full turn
    # so the first ray is not repeated
    max_h = h['min_deg'] + (samples_h - 1) * h['resolution_deg']
    return {
        'samples_h': samples_h,
        'min_ang_h': math.radians(h['min_deg']),
        'max_ang_h': math.radians(max_h),
        'samples_v': v['channels'],
        'min_ang_v': math.radians(v['min_deg']),
        'max_ang_v': math.radians(v['max_deg']),
        'update_rate': override['update_rate'],
        'min_range': r['min'],
        'max_range': r['max'],
        'noise_stddev': noise['lidar']['range_stddev'] if noise else 0.0,
    }


def patch_hesai(urdf_xacro_path, override, noise=None):
    """Swap the stock hesai_lidar macro for ours in the generated robot.urdf.xacro."""
    with open(urdf_xacro_path) as f:
        text = f.read()
    attrs = xt32_macro_attributes(override, noise)
    text, n_inc = re.subn(
        r'\$\(find clearpath_sensors_description\)/urdf/hesai_lidar\.urdf\.xacro',
        '$(find erdem_treadmill_sim)/urdf/hesai_xt32_sim.urdf.xacro', text)

    def repl(m):
        tag = m.group(0)
        keep = {k: re.search(rf'\b{k}="([^"]*)"', tag).group(1) for k in ('name', 'parent_link')}
        return '<xacro:hesai_lidar ' + ' '.join(f'{k}="{v}"' for k, v in {**keep, **attrs}.items()) + '>'

    text, n_call = re.subn(r'<xacro:hesai_lidar\b[^>]*>', repl, text)
    if n_inc == 0 or n_call == 0:
        raise RuntimeError(f'hesai_lidar include/call not found in {urdf_xacro_path}')
    with open(urdf_xacro_path, 'w') as f:
        f.write(text)
    return attrs


# The Hesai housing STL is solid for the sensor: it covers the whole 360 x 32 scan (every ray hits
# the housing inside the 0.05 m min range) while the real XT32 looks through its window. URDF cannot
# set visibility_flags, so the SDF is patched: the housing visual gets LIDAR_HIDDEN_FLAG and the lidar's
# visibility_mask excludes that bit. Every other camera (GUI, ZED) keeps seeing it.


def build_sim_sdf(setup_path, namespace, housing_link='lidar3d_0_base_link', noise=None):
    """robot.urdf.xacro -> <setup_path>/robot_sim.sdf with the lidar housing hidden from the lidar.

    Same xacro arguments as clearpath_platform_description/description.launch.py, converted with
    the same sdformat that Gazebo uses when spawning from /robot_description.
    """
    urdf = os.path.join(setup_path, 'robot_sim.urdf')
    sdf = os.path.join(setup_path, 'robot_sim.sdf')
    with open(urdf, 'w') as f:
        subprocess.run(
            ['xacro', os.path.join(setup_path, 'robot.urdf.xacro'), 'is_sim:=true',
             f'gazebo_controllers:={os.path.join(setup_path, "platform/config/control.yaml")}',
             f'namespace:={namespace}', 'use_fake_hardware:=false',
             'use_manipulation_controllers:=true', 'use_platform_controllers:=true'],
            check=True, stdout=f, stderr=subprocess.DEVNULL)
    out = subprocess.run(['gz', 'sdf', '-p', urdf], check=True, capture_output=True, text=True)
    root = ET.fromstring(out.stdout)
    n_vis = n_lidar = 0
    for visual in root.iter('visual'):
        if f'{housing_link}_visual' in visual.get('name', ''):
            ET.SubElement(visual, 'visibility_flags').text = str(LIDAR_HIDDEN_FLAG)
            n_vis += 1
    for lidar in root.iter('lidar'):
        ET.SubElement(lidar, 'visibility_mask').text = str(0xFFFFFFFF & ~(LIDAR_HIDDEN_FLAG | STRIPE_FLAG))
        n_lidar += 1
    for camera in root.iter('camera'):          # the belt stripes are for the GUI only: no camera renders them
        ET.SubElement(camera, 'visibility_mask').text = str(0xFFFFFFFF & ~STRIPE_FLAG)
    # The stock ZED macro stamps images with <name>_left_camera_optical_frame, which is not a frame
    # of the robot (the real ZED wrapper and zed_description use <name>_left_camera_frame_optical).
    for el in root.iter('optical_frame_id'):
        el.text = el.text.replace('_left_camera_optical_frame', '_left_camera_frame_optical')
    if noise:
        g = noise['imu_gyro']
        for imu_sensor in root.iter('sensor'):
            if imu_sensor.get('type') != 'imu':
                continue
            imu = imu_sensor.find('imu')
            if imu is None:
                imu = ET.SubElement(imu_sensor, 'imu')
            av = imu.find('angular_velocity')
            if av is None:
                av = ET.SubElement(imu, 'angular_velocity')
            for axis in ('x', 'y', 'z'):
                ax = av.find(axis)
                if ax is None:
                    ax = ET.SubElement(av, axis)
                n = ET.SubElement(ax, 'noise', {'type': 'gaussian'})
                for tag, val in (('mean', 0.0), ('stddev', g['stddev']), ('bias_mean', 0.0),
                                 ('bias_stddev', g['bias_stddev']),
                                 ('dynamic_bias_stddev', g['dynamic_bias_stddev']),
                                 ('dynamic_bias_correlation_time', g['dynamic_bias_correlation_time'])):
                    ET.SubElement(n, tag).text = repr(float(val))
    if n_vis == 0 or n_lidar == 0:
        raise RuntimeError(f'lidar housing visual ({n_vis}) or lidar ({n_lidar}) not found in SDF')
    ET.ElementTree(root).write(sdf, encoding='unicode')
    return sdf


def prepare(robot_yaml, setup_path, xt32_yaml=None, namespace='j100_0000', noise_yaml=None):
    """Copy robot.yaml into setup_path, run the Clearpath generators, patch the lidar.

    Returns the path of the robot SDF to spawn."""
    setup_path = os.path.expanduser(setup_path)
    os.makedirs(setup_path, exist_ok=True)
    shutil.copyfile(robot_yaml, os.path.join(setup_path, 'robot.yaml'))
    noise = None
    if noise_yaml:
        with open(noise_yaml) as f:
            noise = yaml.safe_load(f)
    for pkg, exe in GENERATORS:
        path = os.path.join(get_package_prefix(pkg), 'lib', pkg, exe)
        subprocess.run([path, '-s', setup_path], check=True, stdout=subprocess.DEVNULL)
        if exe == 'generate_description' and xt32_yaml:
            # patch before the collision-matrix step: the stock Hesai macro would clash with
            # the lidar links defined in robot.yaml
            with open(xt32_yaml) as f:
                patch_hesai(os.path.join(setup_path, 'robot.urdf.xacro'), yaml.safe_load(f), noise)
    return build_sim_sdf(setup_path, namespace, noise=noise)
