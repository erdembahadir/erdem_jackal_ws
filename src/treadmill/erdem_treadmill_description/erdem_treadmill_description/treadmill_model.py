"""Generate the treadmill SDF model from config/treadmill.yaml.

Treadmill frame: origin on the floor under the belt centre, +x toward the
console (the robot faces +x), +y left, +z up. The belt surface moves toward -x.

Links:
  base   fixed to the world: two low skids
  deck   revolute about the rear roller: frame, side steps, hood, uprights,
         console, handrails (the whole frame tilts with the deck)
  belt   fixed to the deck: thin slab driven by gz TrackController
"""
import argparse
import math
import os
from dataclasses import dataclass, field

import yaml

# Positive incline (front rises) is a positive rotation about this axis.
INCLINE_AXIS = (0.0, -1.0, 0.0)
# Friction direction of the belt collision (perpendicular to the belt motion, as in gz's
# conveyor.sdf). Its sign does not change the direction of motion.
BELT_FDIR1 = (0.0, 1.0, 0.0)
# Measured in gz: a positive TrackController command moves this belt surface toward +x
# (the console), so the rearward belt speed must be sent negated.
BELT_GZ_SIGN = -1.0


@dataclass
class Part:
    """A box or cylinder in the treadmill frame (flat, 0 % incline)."""
    name: str
    link: str                      # 'base' | 'deck' | 'belt'
    shape: str                     # 'box' | 'cylinder'
    center: tuple
    rpy: tuple
    size: tuple                    # box: (x, y, z); cylinder: (radius, length, 0)
    color: tuple = (0.5, 0.5, 0.5, 1.0)
    collision: bool = True
    friction: float = None


@dataclass
class Geometry:
    parts: list = field(default_factory=list)
    pivot: tuple = (0.0, 0.0, 0.0)
    belt_center: tuple = (0.0, 0.0, 0.0)
    max_incline_rad: float = 0.0


def load_params(path):
    """Return the YAML with every {value, status} leaf reduced to its value."""
    with open(path) as f:
        raw = yaml.safe_load(f)

    def strip(node):
        if isinstance(node, dict):
            if 'value' in node and 'status' in node:
                return node['value']
            return {k: strip(v) for k, v in node.items()}
        return node

    return strip(raw)['treadmill']


def build_geometry(p):
    belt, steps, deck = p['belt'], p['side_steps'], p['deck']
    up, hood, con = p['uprights'], p['motor_hood'], p['console']
    rail, fp, inc = p['handrails'], p['footprint'], p['incline']

    L, W, t = belt['length'], belt['width'], belt['thickness']
    zs = belt['surface_height']
    px, pz = -L / 2.0, zs - inc['pivot_below_surface']
    g = Geometry(pivot=(px, 0.0, pz), belt_center=(0.0, 0.0, zs - t / 2.0),
                 max_incline_rad=math.atan(inc['max_percent'] / 100.0))
    add = g.parts.append

    # base: two skids on the floor, outboard of the deck
    sx = fp['width'] / 2.0 - fp['skid_width'] / 2.0
    for side, y in (('left', sx), ('right', -sx)):
        add(Part(f'skid_{side}', 'base', 'box',
                 (fp['length'] / 2.0 - L / 2.0, y, fp['skid_height'] / 2.0), (0, 0, 0),
                 (fp['length'], fp['skid_width'], fp['skid_height']), (0.15, 0.15, 0.15, 1)))

    # belt slab
    add(Part('belt', 'belt', 'box', g.belt_center, (0, 0, 0), (L, W, t),
             (0.05, 0.05, 0.05, 1), friction=belt['friction_mu']))

    # deck frame under belt and steps
    fb = deck['frame_bottom_height']
    top_frame = zs - t
    add(Part('deck_frame', 'deck', 'box', (0.0, 0.0, (fb + top_frame) / 2.0), (0, 0, 0),
             (L, deck['total_width'], top_frame - fb), (0.35, 0.35, 0.37, 1)))

    # side steps and outer edges, flush with the step top
    zt = zs + steps['height_above_belt']
    h = zt - top_frame
    edge = (deck['total_width'] - W - 2 * steps['width']) / 2.0
    for side, s in (('left', 1), ('right', -1)):
        add(Part(f'step_{side}', 'deck', 'box',
                 (0.0, s * (W / 2 + steps['width'] / 2), top_frame + h / 2), (0, 0, 0),
                 (L, steps['width'], h), (0.6, 0.6, 0.62, 1), friction=steps['friction_mu']))
        if edge > 1e-6:
            add(Part(f'edge_{side}', 'deck', 'box',
                     (0.0, s * (W / 2 + steps['width'] + edge / 2), top_frame + h / 2),
                     (0, 0, 0), (L, edge, h), (0.3, 0.3, 0.32, 1), friction=steps['friction_mu']))

    # motor hood in front of the belt
    hx = L / 2 + hood['length'] / 2
    htop = zs + hood['height_above_belt']
    add(Part('motor_hood', 'deck', 'box', (hx, 0.0, (fb + htop) / 2), (0, 0, 0),
             (hood['length'], deck['total_width'], htop - fb), (0.25, 0.25, 0.3, 1)))

    # uprights: lean rearward, top toward -x
    tilt = math.radians(up['tilt_from_vertical'])
    s = up['section']
    yu = up['spacing'] / 2.0 - s / 2.0

    def axis_x(z):
        return up['base_x'] - (z - up['base_z']) * math.tan(tilt)

    zmid = (up['base_z'] + up['top_z']) / 2.0
    ulen = (up['top_z'] - up['base_z']) / math.cos(tilt)
    for side, y in (('left', yu), ('right', -yu)):
        add(Part(f'upright_{side}', 'deck', 'box', (axis_x(zmid), y, zmid), (0, -tilt, 0),
                 (s, s, ulen), (0.08, 0.08, 0.08, 1)))
        # cosmetic bracket joining the upright foot to the hood side
        add(Part(f'bracket_{side}', 'deck', 'box',
                 (up['base_x'], math.copysign(deck['total_width'] / 2 + 0.03, y),
                  up['base_z'] - 0.04), (0, 0, 0),
                 (0.10, 0.10, 0.16), (0.08, 0.08, 0.08, 1), collision=False))

    # console on the upright tops, leaning with them
    zc = con['top_z'] - con['height'] / 2.0
    add(Part('console', 'deck', 'box', (axis_x(zc), 0.0, zc), (0, -tilt, 0),
             (con['depth'], up['spacing'], con['height']), (0.1, 0.12, 0.3, 1)))

    # short handrail arms leaving the console rear face, 'arm_length' rearward
    zr = rail['height']
    x0 = axis_x(zr) - con['depth'] / 2.0
    for side, y in (('left', yu), ('right', -yu)):
        add(Part(f'handrail_{side}', 'deck', 'cylinder',
                 (x0 - rail['arm_length'] / 2.0, y, zr), (0, math.pi / 2, 0),
                 (rail['diameter'] / 2.0, rail['arm_length'], 0), (0.7, 0.7, 0.72, 1)))
    return g


# Visual bit that a lidar does not render (see erdem_treadmill_sim.clearpath_setup): used for the
# window glass, which the real lidar mostly passes through.
LIDAR_HIDDEN_FLAG = 0x00800000
# Visual bit of the moving belt stripes (erdem_treadmill_sim belt_stripes): GUI only, no sensor renders it
# (sensor visibility_mask = all bits except LIDAR_HIDDEN_FLAG and STRIPE_FLAG).
STRIPE_FLAG = 0x00400000


def build_wall_parts(p):
    """Front wall with a window, as boxes in the treadmill frame (name, center, size, solid)."""
    w = p['environment']['front_wall']
    front = p['belt']['length'] / 2.0 + p['motor_hood']['length']
    xc = front + w['distance_from_treadmill_front'] + w['thickness'] / 2.0
    t, W, H = w['thickness'], w['width'], w['height']
    ww, wh, sill, fw = w['window_width'], w['window_height'], w['window_sill_height'], w['window_frame_width']
    top = sill + wh
    side = (W - ww) / 2.0
    box = []

    def add(name, y0, y1, z0, z1, solid=True, depth=t):
        box.append(Part(name, 'wall', 'box', (xc, (y0 + y1) / 2, (z0 + z1) / 2), (0, 0, 0),
                        (depth, y1 - y0, z1 - z0), (0.82, 0.82, 0.8, 1), collision=solid))

    add('wall_left', ww / 2, W / 2, 0, H)
    add('wall_right', -W / 2, -ww / 2, 0, H)
    add('wall_below_window', -ww / 2, ww / 2, 0, sill)
    add('wall_above_window', -ww / 2, ww / 2, top, H)
    add('window_frame_bottom', -ww / 2, ww / 2, sill, sill + fw)
    add('window_frame_top', -ww / 2, ww / 2, top - fw, top)
    add('window_frame_left', ww / 2 - fw, ww / 2, sill + fw, top - fw)
    add('window_frame_right', -ww / 2, -ww / 2 + fw, sill + fw, top - fw)
    g = w['glass_thickness']
    box.append(Part('window_glass', 'wall', 'box', (xc, 0.0, (sill + top) / 2), (0, 0, 0),
                    (g, ww - 2 * fw, wh - 2 * fw), (0.6, 0.8, 0.95, 0.25), collision=False))
    return box


def generate_wall_sdf(p):
    w = p['environment']['front_wall']
    body = []
    for part in build_wall_parts(p):
        c = part.center
        pose = f'<pose>{c[0]:.5f} {c[1]:.5f} {c[2]:.5f} 0 0 0</pose>'
        geom = f'<geometry>{_geom_xml(part)}</geometry>'
        if part.name == 'window_glass':
            body.append(f'<visual name="{part.name}_visual">{pose}{geom}'
                        '<material><ambient>0.6 0.8 0.95 1</ambient><diffuse>0.6 0.8 0.95 1</diffuse></material>'
                        f'<transparency>0.75</transparency><visibility_flags>{LIDAR_HIDDEN_FLAG}</visibility_flags>'
                        '</visual>')
        else:
            body.append(f'<visual name="{part.name}_visual">{pose}{geom}{_material_xml(part.color)}</visual>'
                        f'<collision name="{part.name}_collision">{pose}{geom}</collision>')
    return f'''<?xml version="1.0"?>
<!-- GENERATED from config/treadmill.yaml by erdem_treadmill_description. Do not edit. -->
<sdf version="1.9">
<model name="{w['name']}"><static>true</static>
  <link name="link">
    {chr(10).join('    ' + b for b in body).strip()}
  </link>
</model>
</sdf>
'''


def _rel(c, origin):
    return tuple(a - b for a, b in zip(c, origin))


def _box_inertia(m, x, y, z):
    return (m / 12 * (y * y + z * z), m / 12 * (x * x + z * z), m / 12 * (x * x + y * y))


def _friction_xml(mu, mu2, fdir1):
    f = f'<fdir1>{fdir1[0]} {fdir1[1]} {fdir1[2]}</fdir1>' if fdir1 else ''
    return (f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu2}</mu2>{f}</ode></friction>'
            '</surface>')


def _geom_xml(part):
    if part.shape == 'box':
        sx, sy, sz = part.size
        return f'<box><size>{sx:.5f} {sy:.5f} {sz:.5f}</size></box>'
    return f'<cylinder><radius>{part.size[0]:.5f}</radius><length>{part.size[1]:.5f}</length></cylinder>'


def _material_xml(color):
    c = ' '.join(f'{v:g}' for v in color)
    return f'<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>'


def generate_sdf(p):
    g = build_geometry(p)
    belt, inc = p['belt'], p['incline']
    origin = {'base': (0.0, 0.0, 0.0), 'deck': g.pivot, 'belt': g.belt_center}
    name = p['name']

    links = []
    for lk in ('base', 'deck', 'belt'):
        body = []
        for part in (x for x in g.parts if x.link == lk):
            c = _rel(part.center, origin[lk])
            pose = f'<pose>{c[0]:.5f} {c[1]:.5f} {c[2]:.5f} {part.rpy[0]:.6f} {part.rpy[1]:.6f} {part.rpy[2]:.6f}</pose>'
            body.append(f'<visual name="{part.name}_visual">{pose}<geometry>{_geom_xml(part)}</geometry>'
                        f'{_material_xml(part.color)}</visual>')
            if part.collision:
                if part.name == 'belt':
                    surf = _friction_xml(belt['friction_mu'], belt['friction_mu2'], BELT_FDIR1)
                elif part.friction is not None:
                    surf = _friction_xml(part.friction, part.friction, None)
                else:
                    surf = ''
                body.append(f'<collision name="{part.name}_collision">{pose}'
                            f'<geometry>{_geom_xml(part)}</geometry>{surf}</collision>')
        if lk == 'deck':
            m = p['deck']['mass']
            ixx, iyy, izz = _box_inertia(m, 1.8, 0.9, 1.4)
            cx, cz = 0.5 - g.pivot[0], 0.35 - g.pivot[2]
            inertial = (f'<inertial><pose>{cx:.3f} 0 {cz:.3f} 0 0 0</pose><mass>{m}</mass><inertia>'
                        f'<ixx>{ixx:.3f}</ixx><iyy>{iyy:.3f}</iyy><izz>{izz:.3f}</izz>'
                        '<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')
        elif lk == 'belt':
            m = belt['mass']
            ixx, iyy, izz = _box_inertia(m, belt['length'], belt['width'], belt['thickness'])
            inertial = (f'<inertial><mass>{m}</mass><inertia><ixx>{ixx:.4f}</ixx><iyy>{iyy:.4f}</iyy>'
                        f'<izz>{izz:.4f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')
        else:
            inertial = ''
        pose = origin[lk]
        links.append(f'<link name="{lk}"><pose>{pose[0]:.5f} {pose[1]:.5f} {pose[2]:.5f} 0 0 0</pose>'
                     f'{inertial}\n    ' + '\n    '.join(body) + '\n  </link>')

    ax = INCLINE_AXIS
    sdf = f'''<?xml version="1.0"?>
<!-- GENERATED from config/treadmill.yaml by erdem_treadmill_description. Do not edit. -->
<sdf version="1.9">
<model name="{name}">
  {chr(10).join(links)}

  <joint name="world_fixed" type="fixed"><parent>world</parent><child>base</child></joint>
  <joint name="belt_joint" type="fixed"><parent>deck</parent><child>belt</child></joint>
  <joint name="incline_joint" type="revolute">
    <parent>base</parent><child>deck</child>
    <axis><xyz>{ax[0]:g} {ax[1]:g} {ax[2]:g}</xyz>
      <limit><lower>0</lower><upper>{g.max_incline_rad * 1.05:.6f}</upper><effort>100000</effort></limit>
      <dynamics><damping>0</damping></dynamics>
    </axis>
  </joint>

  <plugin filename="gz-sim-track-controller-system" name="gz::sim::systems::TrackController">
    <link>belt</link>
    <min_velocity>-{p['speed']['max'] + 0.5:g}</min_velocity>
    <max_velocity>{p['speed']['max'] + 0.5:g}</max_velocity>
    <odometry_publish_frequency>20</odometry_publish_frequency>
  </plugin>
  <plugin filename="gz-sim-joint-position-controller-system"
          name="gz::sim::systems::JointPositionController">
    <joint_name>incline_joint</joint_name>
    <topic>/model/{name}/incline_joint_cmd</topic>
    <p_gain>{inc['joint_p_gain']:g}</p_gain>
    <d_gain>{inc['joint_d_gain']:g}</d_gain>
    <i_gain>{inc.get('joint_i_gain', 0):g}</i_gain>
    <i_max>20000</i_max><i_min>-20000</i_min>
    <cmd_max>100000</cmd_max><cmd_min>-100000</cmd_min>
  </plugin>
  <plugin filename="gz-sim-joint-state-publisher-system"
          name="gz::sim::systems::JointStatePublisher"/>
</model>
</sdf>
'''
    return sdf


def _write(out_dir, name, sdf, description):
    mdir = os.path.join(out_dir, name)
    os.makedirs(mdir, exist_ok=True)
    with open(os.path.join(mdir, 'model.sdf'), 'w') as f:
        f.write(sdf)
    with open(os.path.join(mdir, 'model.config'), 'w') as f:
        f.write(f'<?xml version="1.0"?>\n<model><name>{name}</name><version>1.0</version>'
                f'<sdf version="1.9">model.sdf</sdf><description>{description}</description></model>\n')
    return mdir


def write_model(yaml_path, out_dir):
    """Write the treadmill and the front wall as <out_dir>/<name>/model.sdf; return the treadmill dir."""
    p = load_params(yaml_path)
    _write(out_dir, p['environment']['front_wall']['name'], generate_wall_sdf(p),
           'Lab front wall with window (generated)')
    return _write(out_dir, p['name'], generate_sdf(p), 'Voit Pro Z10 treadmill (generated)')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('yaml')
    ap.add_argument('out_dir', help='models directory; <name>/model.sdf is written inside')
    a = ap.parse_args()
    print(write_model(a.yaml, a.out_dir))


if __name__ == '__main__':
    main()
