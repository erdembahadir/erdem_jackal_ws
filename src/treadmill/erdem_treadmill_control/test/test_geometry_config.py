"""controller_node refuses setpoints inside the supervisor's warning margins, so it must use the supervisor's geometry and
warning margins: effective values (C++ default, then control.yaml, then control_robot.yaml) must be equal in both nodes."""
import os
import re

import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KEYS = ['geometry.rear_edge_x', 'geometry.front_obstacle_x', 'geometry.side_edge_y', 'geometry.robot_length',
        'geometry.robot_width', 'margins.x_warn', 'margins.y_warn']


def defaults(cpp):
    src = open(os.path.join(PKG, 'src', cpp)).read()
    return {k: float(v) for k, v in re.findall(r'declare_parameter\("((?:geometry|margins)\.\w+)",\s*([-+0-9.eE]+)\)', src)}


def layered(node, files):
    out = {}
    for f in files:
        p = (yaml.safe_load(open(os.path.join(PKG, 'config', f))).get(node, {}) or {}).get('ros__parameters', {}) or {}
        for grp in ('geometry', 'margins'):
            for k, v in (p.get(grp) or {}).items():
                out[f'{grp}.{k}'] = float(v)
    return out


def check(files):
    ctl = dict(defaults('controller_node.cpp'), **layered('controller_node', files))
    sup = dict(defaults('safety_supervisor_node.cpp'), **layered('safety_supervisor', files))
    for k in KEYS:
        assert k in ctl and k in sup, k
        assert ctl[k] == sup[k], f'{files}: controller_node {k} = {ctl[k]}, safety_supervisor {k} = {sup[k]}'


def test_sim_config():
    check(['control.yaml'])


def test_robot_config():
    check(['control.yaml', 'control_robot.yaml'])
