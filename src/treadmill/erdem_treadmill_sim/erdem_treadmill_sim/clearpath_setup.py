"""Prepare the (untracked) Clearpath setup path from the tracked robot.yaml."""
import math
import os
import re
import shutil
import subprocess

from ament_index_python.packages import get_package_prefix
import yaml

GENERATORS = [
    ('clearpath_generator_common', 'generate_description'),
    ('clearpath_generator_common', 'generate_semantic_description'),
    ('clearpath_generator_gz', 'generate_launch'),
    ('clearpath_generator_gz', 'generate_param'),
]


def xt32_macro_attributes(override):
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
    }


def patch_hesai(urdf_xacro_path, override):
    """Swap the stock hesai_lidar macro for ours in the generated robot.urdf.xacro."""
    with open(urdf_xacro_path) as f:
        text = f.read()
    attrs = xt32_macro_attributes(override)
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


def prepare(robot_yaml, setup_path, xt32_yaml=None):
    """Copy robot.yaml into setup_path, run the Clearpath generators, patch the lidar."""
    setup_path = os.path.expanduser(setup_path)
    os.makedirs(setup_path, exist_ok=True)
    shutil.copyfile(robot_yaml, os.path.join(setup_path, 'robot.yaml'))
    for pkg, exe in GENERATORS:
        path = os.path.join(get_package_prefix(pkg), 'lib', pkg, exe)
        subprocess.run([path, '-s', setup_path], check=True, stdout=subprocess.DEVNULL)
    if xt32_yaml:
        with open(xt32_yaml) as f:
            patch_hesai(os.path.join(setup_path, 'robot.urdf.xacro'), yaml.safe_load(f))
