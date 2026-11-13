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
    d = ct.calibrate(res, 1, tp.R_tm_tag_nominal('hood'), tuple(ref_tm))      # origin = reference tag minus its offset
    assert d['noise']['pos_std_mm_cam_xyz'][0] < 0.2
    c = tp.Calib(d)
    assert np.allclose(c.R, R_ct, atol=1e-6) and np.allclose(c.t, t_ct, atol=2e-4)
    p, e = c.pose(Rtag0, t0)
    assert np.allclose(p, 1e3 * robot_tm, atol=0.5) and np.allclose(e, (0, 0, yaw), atol=1e-6)
    dm, da = c.moved(Rtag1, t1)
    assert dm < 0.2 and da < 1e-6
    dm, da = c.moved(rot('z', 0.5) @ Rtag1, t1 + [0.003, 0, 0])
    assert dm > tp.MOVED_MM and da > tp.MOVED_DEG


def test_tilted_console_face():
    # console tag on a face leaning back by 25 deg, facing the rear; camera behind and above looking forward / down
    Rtag_tm = tp.R_tm_tag_face(25.0, 0.0)
    assert np.allclose(Rtag_tm[:, 2], [-np.cos(np.radians(25)), 0, np.sin(np.radians(25))])       # normal: rear and up
    assert np.isclose(np.linalg.det(Rtag_tm), 1) and np.allclose(Rtag_tm[:, 1] @ Rtag_tm[:, 2], 0)
    assert np.allclose(tp.R_tm_tag_face(90.0), tp.R_tm_tag_nominal('hood'), atol=1e-12)           # flat = the old mode
    R_ct = rot('x', -110) @ rot('z', 180)
    t_ct = np.array([0.0, 0.1, 2.5])
    ref_tm = np.array([2.2, 0.0, 1.0])
    Rc = R_ct @ Rtag_tm; tc = R_ct @ ref_tm + t_ct
    res = [(k, 0.0, {2: (Rc.ravel(), tc, None)}) for k in range(40)]
    d = ct.calibrate(res, 2, Rtag_tm, tuple(ref_tm))
    c = tp.Calib(d)
    assert np.allclose(c.R, R_ct, atol=1e-9) and np.allclose(c.t, t_ct, atol=1e-9)
    # a wrong tilt of 5 deg tilts the recovered x axis: the error that the static robot check has to reveal
    d2 = ct.calibrate(res, 2, tp.R_tm_tag_face(30.0, 0.0), tuple(ref_tm))
    ang = tp.angle_between(np.array(d2['R_cam_treadmill']), R_ct)
    assert 4.9 < ang < 5.1


def _calib_for_ref(Rtag, t):
    d = {'R_cam_treadmill': np.eye(3).tolist(), 't_cam_treadmill_m': [0, 0, 0], 'ref_tag_id': 3,
         'ref_tag_cam': {'R': Rtag.tolist(), 't_m': list(t)}}
    return tp.Calib(d)


def test_camera_moved_threshold_follows_jitter():
    rng = np.random.default_rng(5)
    Rtag = tp.R_tm_tag_nominal('hood'); t0 = np.array([0.14, -0.58, 2.58])
    c = _calib_for_ref(Rtag, t0)

    def window(sd_mm, shift_mm=0.0, n=120):
        ts = t0 + np.array([shift_mm, 0, 0]) * 1e-3 + 1e-3 * sd_mm * rng.standard_normal((n, 3))
        Rs = np.array([Rtag] * n)
        return tp.shift_stats(Rs, ts, c)
    # noisy reference (jitter ~34 mm rms): no move declared over many windows, a 40 mm shift is
    noisy = [window(20.0)['bad'] for _ in range(200)]
    assert sum(noisy) <= 2
    assert window(20.0, shift_mm=40.0)['bad']
    # quiet reference: the 2 mm floor applies
    assert not window(0.1, shift_mm=1.0)['bad']
    assert window(0.1, shift_mm=3.0)['bad']
    s = window(20.0)
    assert s['lim_m'] > 2.0 and s['jm'] > 30
