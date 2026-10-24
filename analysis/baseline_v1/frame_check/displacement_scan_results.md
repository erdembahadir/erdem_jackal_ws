# Registration error vs displacement from the taught pose (robot passive, x0 = +0.03 m, `displacement_scan.py`)
ICP x minus ground truth [mm], one teach per row block; d = ground-truth x minus x0.

| d [mm] | source_voxel 0.08 (v1.2) | 0.04 | 0.02 |
|---|---|---|---|
| -40 | +8.5 | -4.1 | +0.6 |
| -20 | +5.9 | +4.6 | +0.5 |
| -10 | 0.0 | +0.2 | +0.1 |
| 0 (taught pose) | -5.8 | -4.3 | -0.2 |
| +10 | -9.1 | -0.6 | 0.0 |
| +20 | -8.6 | +4.4 | -0.3 |
| +40 | +8.5 | -4.6 | -0.7 |

Same measurement at x0 = 0: +9.2 mm at the taught pose (source_voxel 0.08). The error is periodic in the position with period = source voxel size (80 / 40 mm) and an amplitude that shrinks with the leaf, i.e. the voxel-grid sampling of the source cloud (robot-fixed grid) aliases into the registration. Cost (lidar_pose, 10 Hz): 0.08: 2.9 ms processing / 7.1 ms latency / 1606 source points; 0.04: 10.6 / 21.3 / 5252; 0.02: 24.8 / 46.0 / 10213 (this 32-core machine).
