"""Synthetic fixed-camera video of the belt with AprilTags (tag36h11, IDs 0-3) moving with a known belt-speed profile,
for testing belt_video offline. The belt top surface is a plane; the camera sees a window of it in perspective.

    write_video(path, profile) -> dict with the truth (t, v, t_start, loop_length, ...)
"""
import csv
import json

import cv2
import numpy as np

MM_PX = 2.0                    # plane raster [mm per px]


def profile_ramp(t, t_on=3.0, accel=0.2, v1=1.0 / 3.6):
    """Belt speed [m/s]: 0 until t_on, ramp at accel to v1 (the protocol's belt start)."""
    return np.clip((np.asarray(t) - t_on) * accel, 0.0, v1)


def _tag_raster(tag_id, size_px):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    img = cv2.aruco.drawMarker(d, tag_id, 8)
    return cv2.resize(img, (size_px, size_px), interpolation=cv2.INTER_NEAREST)


K_SYNTH = np.array([[600.0, 0, 400], [0, 600.0, 240], [0, 0, 1]])


def _look(C, T, up=np.array([0, 0, 1.0])):
    f = T - C; f = f / np.linalg.norm(f)
    r = np.cross(f, up); r = r / np.linalg.norm(r)
    return np.vstack([r, np.cross(f, r), f])


def write_video(path, duration=20.0, fps=30.0, loop_length=2.90, window=(0.0, 0.9), width_m=0.40, tag_size=0.100,
                tag_offsets=(0.10, 0.82, 1.55, 2.27), profile=profile_ramp, size=(800, 480), noise=2.0, seed=0,
                t_wall0=None, drop=()):
    """Belt window: plane x in window [m] (along the belt, tags move toward +x), y in [0, width_m]. Tag i sits at belt
    coordinate tag_offsets[i]; it is visible when (offset + travelled) mod loop_length lies in the window.
    Pinhole camera K_SYNTH (no distortion) at (0.45, -0.55, 0.75) m looking at the window centre. With t_wall0 set, also
    writes <path>_frames.csv (seq, t_wall_s; frames in 'drop' (indices) are left out, as dropped frames) and
    <path>_intrinsics.json, as docs/ground_truth/record_oakd.py does."""
    rng = np.random.default_rng(seed)
    x0, x1 = window
    W = int(round((x1 - x0) * 1000 / MM_PX)); Hh = int(round(width_m * 1000 / MM_PX))
    tag_px = int(round(tag_size * 1000 / MM_PX))
    q = tag_px // 8                                    # white quiet zone (1 cell)
    tags = [_tag_raster(i, tag_px) for i in range(len(tag_offsets))]
    # camera: plane raster (W x Hh px) -> image, a perspective view of the window from above and to the side
    C = np.array([0.5 * (x0 + x1), -0.55, 0.75]); T = np.array([0.5 * (x0 + x1), 0.5 * width_m, 0.0])
    R = _look(C, T); t_ = -R @ C
    H_m = K_SYNTH @ np.column_stack([R[:, 0], R[:, 1], t_])          # belt plane [m] -> image
    S_px = np.array([[MM_PX / 1000, 0, x0], [0, -MM_PX / 1000, width_m], [0, 0, 1]])   # raster px -> plane [m] (row 0 = far edge: not mirrored)
    Hc = H_m @ S_px
    Hc = Hc / Hc[2, 2]
    vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'MJPG'), fps, size)
    if not vw.isOpened():
        raise IOError(f'cannot write {path}')
    n = int(round(duration * fps))
    t = np.arange(n) / fps
    v = profile(t)
    s = np.concatenate([[0.0], np.cumsum(0.5 * (v[1:] + v[:-1]) / fps)])     # travelled belt length [m]
    tex = (215 + 20 * rng.random((Hh, W))).astype(np.uint8)                   # light belt texture (moves with the belt below)
    written = []
    for k in range(n):
        if k in drop:
            continue
        written.append(k)
        shift = int(round(s[k] * 1000 / MM_PX)) % W
        plane = np.roll(tex, shift, axis=1)
        for i, off in enumerate(tag_offsets):
            xb = (off + s[k]) % loop_length                                  # tag's leading edge position along the loop
            c = int(round((xb - x0) * 1000 / MM_PX))                          # column of the tag's left (rear) edge
            r0 = (Hh - tag_px) // 2
            for cc in range(-q, tag_px + q):                                 # white quiet zone + tag, clipped to the window
                col = c + cc
                if 0 <= col < W:
                    plane[r0 - q:r0 + tag_px + q, col] = 255
                    if 0 <= cc < tag_px:
                        plane[r0:r0 + tag_px, col] = tags[i][:, cc]
        img = cv2.warpPerspective(plane, Hc, size, flags=cv2.INTER_LINEAR, borderValue=60)
        img = cv2.GaussianBlur(img, (3, 3), 0.7)
        img = np.clip(img + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
        vw.write(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))
    vw.release()
    if t_wall0 is not None:
        with open(path + '_frames.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['seq', 't_host_mono_s', 't_wall_s', 't_device_s', 'exposure_us'])
            for k in written:
                w.writerow([k, f'{t[k]:.6f}', f'{t_wall0 + t[k]:.6f}', f'{t[k]:.6f}', ''])
        json.dump({'K': K_SYNTH.tolist(), 'dist': [0.0] * 5, 'width': size[0], 'height': size[1], 'note': 'synthetic pinhole'},
                  open(path + '_intrinsics.json', 'w'))
    t_on = None
    k = np.where(v >= 0.05)[0]
    if len(k):
        k = k[0]; t_on = t[k - 1] + (0.05 - v[k - 1]) / (v[k] - v[k - 1]) / fps
    return dict(t=t, v=v, s=s, t_start=t_on, loop_length=loop_length, fps=fps, mm_px=MM_PX, H_cam=Hc)
