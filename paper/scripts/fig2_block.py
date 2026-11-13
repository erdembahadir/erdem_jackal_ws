#!/usr/bin/env python3
"""Fig. 2: control architecture (drawn)."""
from figcommon import DOUBLE, SINGLE, MM, plt, save

fig = plt.figure(figsize=(DOUBLE * MM, 68 * MM)); ax = fig.add_axes([0.0, 0.0, 1.0, 1.0])
B = {'lidar': (0.02, 0.62, 'Lidar\n(Hesai XT32, 10 Hz)'), 'loc': (0.20, 0.62, 'Scan-to-reference\nlocalizer'), 'odo': (0.02, 0.28, 'Wheel odometry\n+ IMU (gyro)'),
     'ekf': (0.38, 0.45, 'EKF\nx, y, yaw, belt speed\n(lidar delay comp.)'), 'ctl': (0.58, 0.45, 'Controller plugin\nPID / SMC / ADRC\n(+ belt-speed FF)'),
     'sup': (0.77, 0.45, 'Safety supervisor\nlimits, barriers,\nfault behaviour'), 'plat': (0.77, 0.08, 'Platform\n(skid steer)'), 'gt': (0.02, 0.0, 'OAK-D 120 fps\nground truth (offline only)')}
for k, (x, y, t) in B.items():
    bw = 0.21 if k == 'gt' else 0.17
    ax.add_patch(plt.Rectangle((x, y), bw, 0.25, fc='#eef3fb' if k != 'gt' else 'white', ec='k', lw=0.7, ls='-' if k != 'gt' else '--'))
    ax.text(x + bw / 2, y + 0.125, t, ha='center', va='center', fontsize=7)
arr = lambda a, b, txt='', **kw: ax.annotate('', xy=b, xytext=a, arrowprops=dict(arrowstyle='->', lw=0.8, **kw))
arr((0.19, 0.745), (0.20, 0.745)); arr((0.37, 0.745), (0.42, 0.70)); arr((0.19, 0.405), (0.38, 0.52)); arr((0.55, 0.575), (0.58, 0.575)); arr((0.75, 0.575), (0.77, 0.575))
arr((0.855, 0.45), (0.855, 0.33)); ax.text(0.86, 0.38, ' v, w', fontsize=7)
arr((0.77, 0.20), (0.19, 0.30), connectionstyle='arc3,rad=0.15'); ax.text(0.5, 0.22, 'robot motion on the belt (belt speed = disturbance)', fontsize=7, ha='center')
ax.text(0.665, 0.73, 'setpoint (x0, 0, 0)', fontsize=7, ha='center')
ax.set_xlim(0, 1); ax.set_ylim(-0.02, 1); ax.axis('off')
save(fig, 'fig2_block')
