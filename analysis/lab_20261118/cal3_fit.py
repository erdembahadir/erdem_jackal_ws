#!/usr/bin/env python3
"""Item 1: camera (tag 0, camera frame) vs lidar pose at the still plateaus of cal_static3 (lidar = reference, no ruler, no tilt). Needs ROS (bag) + data/*_tagcam.csv (tagcam.py).
Plateaus: camera-still segments (cal3_plateaus.py); only those with lidar poses are fitted (lidar localizer had no poses 75.6-399.8 s)."""
import csv, sys, numpy as np
sys.path.insert(0, '../lateral')
from cal3_plateaus import load, plateaus, lid
H_TAG, H_BELT = 212.0, 194.0
rows = []
for name in ('cal_static3_oakd.replaced_20261118_183506', 'cal_static3_oakd'):
    t, P0, P3 = load(name)
    for a, b in plateaus(t, P0):
        k = (t >= a + 1) & (t <= b - 1); kl = (lid[:, 0] >= a + 1) & (lid[:, 0] <= b - 1)
        c = np.nanmedian(P0[k], 0)
        if kl.sum() > 20:
            rows.append(dict(rec=name.replace('cal_static3_oakd', 'final' if name == 'cal_static3_oakd' else 'attempt1'), t0=a, t1=b, cam=c, lx=1e3 * lid[kl, 1].mean(), ly=1e3 * lid[kl, 2].mean(),
                             lyaw=np.degrees(lid[kl, 3].mean()), lsd=1e3 * lid[kl, 1].std(), n=int(kl.sum())))
C = np.array([r['cam'] for r in rows]); Lx = np.array([[r['lx'], r['ly']] for r in rows])
# plane through the camera points (SVD): axes u (largest spread), v; normal n
Cm = C.mean(0); U, S, Vt = np.linalg.svd(C - Cm); uv = (C - Cm) @ Vt[:2].T
def sim(A, B):   # B ~ s R A + t, R may include a reflection
    best = None
    for refl in (1, -1):
        A2 = A * np.array([1, refl]); am, bm = A2.mean(0), B.mean(0)
        H = (A2 - am).T @ (B - bm); Uu, Ss, Vv = np.linalg.svd(H); Rm = Vv.T @ Uu.T
        if np.linalg.det(Rm) < 0: Vv[-1] *= -1; Rm = Vv.T @ Uu.T
        s = Ss.sum() / ((A2 - am) ** 2).sum(); res = B - (s * (A2 - am) @ Rm.T + bm)
        if best is None or (res ** 2).sum() < best[0]: best = ((res ** 2).sum(), s, Rm, refl, am, bm, res)
    return best
_, s, Rm, refl, am, bm, res = sim(uv, Lx)
ang = np.degrees(np.arctan2(Rm[1, 0], Rm[0, 0]))
print('plateaus with lidar:', len(rows))
for r, e in zip(rows, res): print(f"  {r['rec']:8s} {r['t0']:6.1f}-{r['t1']:6.1f} cam {np.round(r['cam'],1)} lidar x {r['lx']:7.2f} y {r['ly']:6.2f} yaw {r['lyaw']:6.3f} deg  resid {e[0]:+.2f} {e[1]:+.2f} mm")
print(f'2D similarity camera-plane -> lidar: scale {s:.4f}, rotation {ang:.2f} deg, reflection {"yes" if refl<0 else "no"}, rms residual {np.sqrt((res**2).sum(1).mean()):.2f} mm; plane normal tilt from camera axis {np.degrees(np.arccos(abs(Vt[2,2]))):.1f} deg; singular values (mm) {np.round(S,1)}')
# affine fit lidar = A uv + b: the belt axes (lidar x, y) as 3D directions in the camera frame (A^-1 columns), their angle and the per-axis scale
X = np.c_[uv, np.ones(len(uv))]; coef, *_ = np.linalg.lstsq(X, Lx, rcond=None); A = coef[:2].T; Ai = np.linalg.inv(A)
ex3 = Vt[:2].T @ Ai[:, 0]; ey3 = Vt[:2].T @ Ai[:, 1]      # camera mm per lidar mm along belt x / y
cosang = ex3 @ ey3 / np.linalg.norm(ex3) / np.linalg.norm(ey3)
resA = Lx - X @ coef
print(f'affine fit (6 parameters): rms residual {np.sqrt((resA**2).sum(1).mean()):.2f} mm; camera mm per lidar mm: along belt x {np.linalg.norm(ex3):.3f}, along belt y {np.linalg.norm(ey3):.3f}; angle between the belt x and y axes in the camera frame {np.degrees(np.arccos(cosang)):.1f} deg (90 = orthogonal)')
print('belt x axis in the camera frame', np.round(ex3 / np.linalg.norm(ex3), 3), ' belt y axis', np.round(ey3 / np.linalg.norm(ey3), 3), '; angle belt x to optical axis', round(np.degrees(np.arccos(abs(ex3[2]) / np.linalg.norm(ex3))), 1), 'deg')
# direct x-step check: plateau pair with the largest lidar dx
i, j = max(((i, j) for i in range(len(rows)) for j in range(len(rows))), key=lambda p: abs(Lx[p[0], 0] - Lx[p[1], 0]) if abs(Lx[p[0], 1] - Lx[p[1], 1]) < 5 else 0)
dc = C[j] - C[i]; dl = Lx[j] - Lx[i]
print(f'x step {dl[0]:.1f} mm (lidar, dy {dl[1]:.1f}): camera 3D distance {np.linalg.norm(dc):.1f} mm ({np.round(dc,1)}) -> ratio {np.linalg.norm(dc)/np.linalg.norm(dl):.3f}')
# y step
i, j = max(((i, j) for i in range(len(rows)) for j in range(len(rows))), key=lambda p: abs(Lx[p[0], 1] - Lx[p[1], 1]) if abs(Lx[p[0], 0] - Lx[p[1], 0]) < 6 else 0)
dc = C[j] - C[i]; dl = Lx[j] - Lx[i]
print(f'y step {dl[1]:.1f} mm (lidar, dx {dl[0]:.1f}): camera 3D {np.round(dc,1)} |{np.linalg.norm(dc):.1f}| -> ratio {np.linalg.norm(dc)/np.linalg.norm(dl):.3f}')
mm_deg = H_TAG * np.pi / 180
print(f'lever arm: tag {H_TAG:.0f} mm above the belt (belt {H_BELT:.0f} mm above the floor): {mm_deg:.2f} mm lateral per degree of roll about the wheel-contact line (tag centre; {H_TAG+H_BELT:.0f} mm above the floor if the axis were the floor)')
import json
json.dump(dict(Cm=Cm.tolist(), V=Vt[:2].tolist(), s=float(s), R=Rm.tolist(), refl=int(refl), am=am.tolist(), bm=bm.tolist(), A_affine=A.tolist(), coef_affine=coef.tolist(),
               tag3_cam_median_mm=None, note='camera tag-0 3D position [mm] -> lidar (x, y) [mm]: uv=(P-Cm)@V.T*[1,refl]; lidar = s*(uv-am)@R.T+bm (similarity, used for the drift runs); affine: [uv,1]@coef_affine'),
          open('data/cal3_map.json', 'w'), indent=1)
with open('data/cal3_fit.csv', 'w') as f:
    w = csv.writer(f); w.writerow(['rec', 't0_s', 't1_s', 'cam_x_mm', 'cam_y_mm', 'cam_z_mm', 'lidar_x_mm', 'lidar_y_mm', 'lidar_yaw_deg', 'res_x_mm', 'res_y_mm'])
    for r, e in zip(rows, res): w.writerow([r['rec'], f"{r['t0']:.1f}", f"{r['t1']:.1f}", *np.round(r['cam'], 2), round(r['lx'], 2), round(r['ly'], 2), round(r['lyaw'], 3), *np.round(e, 2)])
