#!/usr/bin/env python3
"""Fig. 2: control architecture (drawn): signal paths on the robot (solid), the EKF belt-speed feed-forward path to the controller (bold),
and the offline paths on the PC (dashed): OAK-D camera and the treadmill's FTMS console log, which no robot node receives."""
from matplotlib.patches import Rectangle
from figcommon import DOUBLE, MM, plt, save

fig = plt.figure(figsize=(DOUBLE * MM, 70 * MM)); ax = fig.add_axes([0.0, 0.0, 1.0, 1.0])
ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis('off')
W, H = 0.15, 0.17
B = {'lidar': (0.01, 0.72, 'Lidar\n(Hesai XT32, 10 Hz)'), 'loc': (0.20, 0.72, 'Scan-to-reference\nlocalizer'),
     'odo': (0.01, 0.44, 'Wheel speed\n+ gyro'), 'ekf': (0.39, 0.58, 'EKF\nx, y, yaw, $\\hat v_b$\n(delay comp.)'),
     'ctl': (0.59, 0.58, 'Controller\nPID / SMC / ADRC'), 'sup': (0.79, 0.58, 'Safety supervisor\nlimits, barriers,\nfault behaviour'),
     'plat': (0.79, 0.27, 'Platform\n(skid steer)'), 'cam': (0.01, 0.05, 'OAK-D camera\n120 fps'), 'ftms': (0.39, 0.05, 'Treadmill console\n(FTMS set point)'),
     'log': (0.20, 0.05, 'PC logger\n(offline analysis)')}
for k, (x, y, t) in B.items():
    off = k in ('cam', 'ftms', 'log')
    ax.add_patch(Rectangle((x, y), W, H, fill=False, ec='black', lw=0.7, ls='--' if off else '-'))
    ax.text(x + W / 2, y + H / 2, t, ha='center', va='center', fontsize=7)
c = lambda k, dx=0.5, dy=0.5: (B[k][0] + dx * W, B[k][1] + dy * H)


def arr(a, b, lw=0.7, ls='-', txt=None, txy=None, ha='center'):
    ax.annotate('', xy=b, xytext=a, arrowprops=dict(arrowstyle='-|>', lw=lw, ls=ls, color='black', mutation_scale=7, shrinkA=0, shrinkB=0))
    if txt:
        ax.text(*txy, txt, fontsize=7, ha=ha, va='center')


arr(c('lidar', 1, 0.5), c('loc', 0, 0.5), txt='scan', txy=(0.18, 0.835))
arr(c('loc', 1, 0.5), c('ekf', 0, 0.8), txt='pose', txy=(0.37, 0.85))
arr(c('odo', 1, 0.5), c('ekf', 0, 0.2), txt='$v$, $\\omega$', txy=(0.27, 0.61))
arr(c('ekf', 1, 0.7), c('ctl', 0, 0.7), txt='$\\hat x, \\hat y, \\hat\\psi$', txy=(0.565, 0.73))
arr(c('ekf', 1, 0.3), c('ctl', 0, 0.3), lw=1.6, txt='$\\hat v_b$\n(feed-\nforward)', txy=(0.565, 0.50))
arr(c('ctl', 1, 0.5), c('sup', 0, 0.5), txt='$v, \\omega$', txy=(0.77, 0.69))
arr((0.665, 0.86), c('ctl', 0.5, 1), txt='set point', txy=(0.675, 0.86), ha='left')
arr(c('sup', 0.5, 0), c('plat', 0.5, 1), txt=' $v, \\omega$', txy=(0.87, 0.51), ha='left')
ax.plot([B['plat'][0], 0.08], [B['plat'][1] + H / 2, B['plat'][1] + H / 2], color='black', lw=0.7)
arr((0.08, B['plat'][1] + H / 2), c('odo', 0.5, 0))
ax.text(0.45, 0.375, 'robot motion on the belt; belt speed $v_b$ = disturbance (not measured by the robot)', fontsize=7, ha='center')
arr(c('cam', 1, 0.5), c('log', 0, 0.5), ls='--')
arr(c('ftms', 0, 0.5), c('log', 1, 0.5), ls='--')
ax.text(0.60, 0.135, 'offline only: logged on the PC, never an input\nto the localizer, the EKF, the controller or the supervisor', fontsize=7, ha='left', va='center')
save(fig, 'fig2_block')
