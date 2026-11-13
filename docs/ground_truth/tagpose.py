#!/usr/bin/env python3
"""Tag pose helpers shared by record_oakd.py, calibrate_treadmill.py and the offline tools (OFFLINE GROUND TRUTH ONLY: no ROS, no
network; never an input to the estimator, controller or supervisor).

Frames
- Camera: OpenCV, x right, y down in the image, z = depth along the optical axis.
- Tag (solvePnP marker frame of a tag36h11 tag): x right, y up (towards the page-top edge of the printed tag), z out of the tag, towards the
  viewer. A tag facing the camera upright has R_cam_tag = diag(1, -1, -1).
- Treadmill (from the reference tag, calibrate_treadmill.py): x along the belt towards the hood, y lateral (to the left, ROS convention),
  z up. Origin = the reference tag centre minus its offset (0 unless given).
- Euler angles: R = Rz(yaw) Ry(pitch) Rx(roll) of the tag RELATIVE TO ITS NOMINAL MOUNTING (top edge towards the hood, flat, face up = all 0).
  In the camera frame the nominal pose is the tag facing the camera upright.
"""
import json
import os
import sys

import numpy as np

CALIB_DEFAULT = os.path.expanduser('~/erdem_jackal_data/ground_truth/T_cam_treadmill.json')
FACE = np.diag([1.0, -1.0, -1.0])
UP_DIR = {'hood': (1, 0, 0), 'rear': (-1, 0, 0), 'left': (0, 1, 0), 'right': (0, -1, 0)}
MOVED_MM, MOVED_DEG = 2.0, 0.2


def load_cv2():
    try:
        import cv2
    except ImportError:
        sys.path.append('/usr/lib/python3/dist-packages')
        import cv2
    return cv2


def obj_points(size=0.100):
    h = size / 2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)


def solve(cv2, corners, K, D, obj):
    """(ok, rvec, tvec) of one tag: IPPE_SQUARE, then Levenberg-Marquardt (IPPE alone is several degrees off for a face-on tag with this
    lens's 8-term distortion)."""
    c = np.asarray(corners, np.float32).reshape(4, 2)
    ok, rv, tv = cv2.solvePnP(obj, c, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return False, None, None
    rv, tv = cv2.solvePnPRefineLM(obj, c, K, D, rv, tv)
    return True, rv, tv


def euler_zyx(R):
    """(roll, pitch, yaw) [deg] of R = Rz Ry Rx."""
    return (float(np.degrees(np.arctan2(R[2, 1], R[2, 2]))), float(np.degrees(-np.arcsin(np.clip(R[2, 0], -1, 1)))),
            float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))))


def mean_rotation(Rs):
    U, _, Vt = np.linalg.svd(np.mean(Rs, axis=0))
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    return R


def angle_between(Ra, Rb):
    """Rotation angle [deg] of Ra^T Rb."""
    return float(np.degrees(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1))))


def R_tm_tag_nominal(up='hood'):
    """Rotation of a flat, face-up tag in the treadmill frame whose top edge points to `up` (hood / rear / left / right)."""
    y = np.array(UP_DIR[up], float)
    z = np.array([0.0, 0.0, 1.0])
    return np.column_stack([np.cross(y, z), y, z])


def R_tm_tag_face(face_tilt_deg=0.0, spin_deg=0.0, normal=None, top=None):
    """Rotation of a tag mounted on a tilted face (e.g. the treadmill console, facing the rear) in the treadmill frame (x hood, y left, z up).
    face_tilt_deg: angle of the tag normal above the horizontal rear direction: 0 = vertical face looking to the rear (normal -x, top edge up),
    90 = flat face looking up (normal +z, top edge to the hood); positive = face leans back (looks up). spin_deg: rotation of the tag about its
    own normal (counter-clockwise seen from the front; 0 = top edge up the face). normal / top (3-vectors in the treadmill frame) override
    both: the tag's outward normal and the direction of its top edge (made perpendicular to the normal)."""
    if normal is None:
        t = np.radians(face_tilt_deg)
        normal = np.array([-np.cos(t), 0.0, np.sin(t)])
        top = np.array([np.sin(t), 0.0, np.cos(t)])
    z = np.asarray(normal, float); z = z / np.linalg.norm(z)
    y = np.asarray(top, float); y = y - np.dot(y, z) * z; y = y / np.linalg.norm(y)
    x = np.cross(y, z)
    R = np.column_stack([x, y, z])
    if spin_deg:
        a = np.radians(spin_deg); c, s_ = np.cos(a), np.sin(a)
        R = R @ np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])
    return R


class Calib:
    """T_cam_treadmill.json: treadmill -> camera, p_cam = R p_tm + t."""

    def __init__(self, d):
        self.d = d
        self.R = np.array(d['R_cam_treadmill'], float).reshape(3, 3)
        self.t = np.array(d['t_cam_treadmill_m'], float)
        self.ref_id = int(d['ref_tag_id'])
        self.ref_R = np.array(d['ref_tag_cam']['R'], float).reshape(3, 3)
        self.ref_t = np.array(d['ref_tag_cam']['t_m'], float)
        self.stamp = d.get('timestamp_iso', '?')
        self.robot_up = d.get('robot_tag_up', 'hood')
        self.R_nom_robot = R_tm_tag_nominal(self.robot_up)

    @classmethod
    def load(cls, path=CALIB_DEFAULT):
        path = os.path.expanduser(path)
        if not os.path.isfile(path):
            return None
        return cls(json.load(open(path)))

    def pose(self, R_cam_tag, t_cam_tag):
        """(x, y, z) [mm] and (roll, pitch, yaw) [deg] of a tag in the treadmill frame (angles relative to the nominal mounting)."""
        p = self.R.T @ (np.asarray(t_cam_tag, float).ravel() - self.t)
        Rr = (self.R.T @ R_cam_tag) @ self.R_nom_robot.T
        return tuple(1e3 * p), euler_zyx(Rr)

    def moved(self, R_cam_ref, t_cam_ref):
        """(delta position [mm], delta angle [deg]) of the reference tag now against the calibration."""
        return 1e3 * float(np.linalg.norm(np.asarray(t_cam_ref).ravel() - self.ref_t)), angle_between(self.ref_R, R_cam_ref)


def shift_stats(Rs, ts, calib):
    """Camera-moved statistics of the reference tag over a window (rotation matrices Rs [n,3,3], translations ts [n,3] in the camera frame):
    shift of the window mean against the calibration (dm [mm], da [deg]), jitter (rms scatter about the window mean: jm [mm], ja [deg]), the standard
    error of the window mean (jitter / sqrt(N_eff), N_eff = N (1 - r1) / (1 + r1) from the lag-1 autocorrelation of the noisiest axis, so correlated
    vibration counts as fewer independent samples) and the limits: a move is declared only if the shift exceeds max(2 mm / 0.2 deg, 3 x standard error)."""
    Rs = np.asarray(Rs); ts = np.asarray(ts, float)
    n = len(ts)
    Rm = mean_rotation(Rs)
    dm, da = calib.moved(Rm, ts.mean(axis=0))
    var = np.var(ts, axis=0)
    jm = 1e3 * float(np.sqrt(var.sum()))
    ja = float(np.sqrt(np.mean([angle_between(Rm, R) ** 2 for R in Rs])))
    x = ts[:, int(np.argmax(var))] - ts[:, int(np.argmax(var))].mean()
    r1 = float(np.clip(np.dot(x[:-1], x[1:]) / max(np.dot(x, x), 1e-30), 0.0, 0.95))
    neff = max(1.0, n * (1 - r1) / (1 + r1))
    se_m, se_a = jm / np.sqrt(neff), ja / np.sqrt(neff)
    lim_m, lim_a = max(MOVED_MM, 3 * se_m), max(MOVED_DEG, 3 * se_a)
    return {'dm': dm, 'da': da, 'jm': jm, 'ja': ja, 'se_m': se_m, 'se_a': se_a, 'lim_m': lim_m, 'lim_a': lim_a, 'neff': neff,
            'bad': bool(dm > lim_m or da > lim_a)}


# ---- recording workers (spawned processes): one task = (seq, t_wall, jpeg bytes) -> (seq, t_wall, {id: (R9, t3, tm_pose or None)}) ----
_W = {}


def worker_init(K, D, tag_size, ids, calib_dict):
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)       # Ctrl-C goes to the whole process group: the parent stops the workers, they must not die with tracebacks
    cv2 = load_cv2()
    cv2.setNumThreads(1)
    _W['cv2'] = cv2
    _W['K'], _W['D'], _W['ids'] = np.array(K), np.array(D), set(ids)
    _W['obj'] = obj_points(tag_size)
    d36 = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    prm = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create') else cv2.aruco.DetectorParameters()
    prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    _W['det'] = (lambda img: cv2.aruco.detectMarkers(img, d36, parameters=prm))
    _W['calib'] = Calib(calib_dict) if calib_dict else None


def worker_task(task):
    cv2 = _W['cv2']
    seq, tw, data = task
    img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)
    out = {}
    if img is not None:
        corners, ids, _ = _W['det'](img)
        if ids is not None:
            for c, i in zip(corners, ids.ravel()):
                if int(i) in _W['ids']:
                    ok, rv, tv = solve(cv2, c, _W['K'], _W['D'], _W['obj'])
                    if ok:
                        R = cv2.Rodrigues(rv)[0]
                        tm = None
                        if _W['calib'] is not None:
                            p, e = _W['calib'].pose(R, tv)
                            tm = (p, e)
                        out[int(i)] = (R.ravel(), tv.ravel(), tm)
    return seq, tw, out
