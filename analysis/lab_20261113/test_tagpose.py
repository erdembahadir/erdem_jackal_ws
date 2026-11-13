import os
import sys

import numpy as np

GT = os.path.join(os.path.dirname(__file__), '..', '..', 'docs', 'ground_truth')
sys.path.insert(0, GT)
import calibrate_treadmill as ct  # noqa: E402
import tagpose as tp  # noqa: E402


def rot(axis, deg):
    a = np.radians(deg); c, s = np.cos(a), np.sin(a)
    return {'x': np.array([[1, 0, 0], [0, c, -s], [0, s, c]]), 'y': np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
            'z': np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[axis]


def test_euler_roundtrip():
    R = rot('z', 20) @ rot('y', -5) @ rot('x', 7)
    assert np.allclose(tp.euler_zyx(R), (7, -5, 20), atol=1e-9)


def test_nominal_hood_tag():
    R = tp.R_tm_tag_nominal('hood')
    assert np.allclose(R @ [0, 1, 0], [1, 0, 0]) and np.allclose(R @ [0, 0, 1], [0, 0, 1]) and np.isclose(np.linalg.det(R), 1)


def test_calibration_recovers_treadmill_frame():
    # truth: treadmill -> camera, camera looking at the belt obliquely
    R_ct = rot('x', 120) @ rot('z', 30)
    t_ct = np.array([0.10, -0.05, 1.2])
    ref_tm = np.array([0.30, 0.50, 0.02])         # reference tag on the rail, top edge to the hood, flat
    robot_tm = np.array([0.03, -0.01, 0.15]); yaw = 4.0
    Rtag1 = R_ct @ tp.R_tm_tag_nominal('hood'); t1 = R_ct @ ref_tm + t_ct
    Rtag0 = R_ct @ (rot('z', yaw) @ tp.R_tm_tag_nominal('hood')); t0 = R_ct @ robot_tm + t_ct
    rng = np.random.default_rng(0)
    res = [(k, 0.0, {1: (Rtag1.ravel(), t1 + 1e-4 * rng.standard_normal(3), None)}) for k in range(50)]
    d = ct.calibrate(res, 1, 'hood', tuple(ref_tm))      # origin = reference tag minus its offset
    assert d['noise']['pos_std_mm_cam_xyz'][0] < 0.2
    c = tp.Calib(d)
    assert np.allclose(c.R, R_ct, atol=1e-6) and np.allclose(c.t, t_ct, atol=2e-4)
    p, e = c.pose(Rtag0, t0)
    assert np.allclose(p, 1e3 * robot_tm, atol=0.5) and np.allclose(e, (0, 0, yaw), atol=1e-6)
    dm, da = c.moved(Rtag1, t1)
    assert dm < 0.2 and da < 1e-6
    dm, da = c.moved(rot('z', 0.5) @ Rtag1, t1 + [0.003, 0, 0])
    assert dm > tp.MOVED_MM and da > tp.MOVED_DEG
