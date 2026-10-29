#!/usr/bin/env python3
"""Frames and the teach-and-hold reference: top view of the belt with the treadmill frame, base_link at the setpoint, the lidar
frame, the supervisor limits; side view with the heights. Geometry from control.yaml (geometry.*, margins.*, setpoint),
estimator.yaml (target_x, base_height, laser_z / laser_yaw), docs/lab_results_20261028.md (belt 1.40 x 0.50 m measured).

  python3 frames.py <out.png> [out.pdf]
"""
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, Rectangle

BLUE, ORANGE, GREEN, GREY, RED = '#2a78d6', '#eb6834', '#1baf7a', '#888888', '#c0392b'
L_BELT, W_BELT = 1.40, 0.50          # measured walking surface
REAR, HOOD, SIDE = -0.70, 0.70, 0.25  # control.yaml geometry
RL, RW = 0.508, 0.43                  # robot footprint with fenders
X0 = 0.03                             # setpoint = reference capture pose
X_WARN, X_ESTOP, Y_WARN, Y_ESTOP = 0.10, 0.05, 0.015, 0.005


def axes_arrows(ax, x, y, size, ang_deg, color, label, xl='x', yl='y'):
    import math
    a = math.radians(ang_deg)
    for (dx, dy), t in (((math.cos(a), math.sin(a)), xl), ((-math.sin(a), math.cos(a)), yl)):
        ax.add_patch(FancyArrowPatch((x, y), (x + size * dx, y + size * dy), arrowstyle='-|>', mutation_scale=12, color=color, lw=1.8))
        ax.text(x + 1.15 * size * dx, y + 1.15 * size * dy, t, color=color, ha='center', va='center', fontsize=9)
    if label:
        ax.text(x - 0.02, y - 0.035, label, color=color, fontsize=9, ha='right', va='top')


def main(out_png, out_pdf=None):
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(12.5, 4.6), gridspec_kw={'width_ratios': [2.3, 1]})
    # ---- top view
    ax.add_patch(Rectangle((REAR, -W_BELT / 2), L_BELT, W_BELT, fc='#eef2f7', ec=GREY, lw=1))
    for xs in (-0.55, -0.35, -0.15, 0.05, 0.25, 0.45, 0.65):
        ax.annotate('', xy=(xs - 0.08, -0.232), xytext=(xs, -0.232), arrowprops=dict(arrowstyle='->', color=GREY, lw=0.8))
    ax.text(-0.45, -0.275, 'belt surface (1.40 x 0.50 m) moves toward -x at v_b', color='#555555', fontsize=8.5, ha='center', va='top')
    ax.add_patch(Rectangle((HOOD, -0.33), 0.06, 0.66, fc='#d9d9d9', ec=GREY))
    ax.text(HOOD + 0.03, 0.0, 'motor hood /\nconsole', rotation=90, ha='center', va='center', fontsize=8.5)
    # supervisor limits on the footprint (estop) drawn as the allowed range of the footprint edges
    ax.axvline(REAR + X_ESTOP, color=RED, lw=0.8, ls='--'); ax.axvline(HOOD - X_ESTOP, color=RED, lw=0.8, ls='--')
    ax.axvline(REAR + X_WARN, color=ORANGE, lw=0.8, ls=':'); ax.axvline(HOOD - X_WARN, color=ORANGE, lw=0.8, ls=':')
    for s in (1, -1):
        ax.axhline(s * (SIDE - Y_ESTOP), color=RED, lw=0.8, ls='--', xmin=0.05, xmax=0.92)
    ax.text(REAR + X_ESTOP + 0.01, 0.29, 'estop 5 cm', color=RED, fontsize=8)
    ax.text(HOOD - X_WARN - 0.01, 0.29, 'warn 10 cm', color=ORANGE, fontsize=8, ha='right')
    # robot at the setpoint
    ax.add_patch(Rectangle((X0 - RL / 2, -RW / 2), RL, RW, fc='none', ec=BLUE, lw=1.6))
    ax.text(X0 + RL / 2 - 0.01, -RW / 2 + 0.03, 'Jackal footprint 0.508 x 0.43 m\nat the setpoint x0 = +0.03 m', color=BLUE, fontsize=8.5, va='bottom', ha='right')
    axes_arrows(ax, 0.0, 0.0, 0.26, 0, '#333333', '')
    ax.text(-0.03, -0.03, 'treadmill frame\n(origin: belt centre,\non the belt surface)', color='#333333', fontsize=8.5, ha='right', va='top')
    axes_arrows(ax, X0, 0.0, 0.13, 0, BLUE, '', xl='', yl='')
    ax.text(X0 + 0.07, -0.035, 'base_link (x, y)', color=BLUE, fontsize=9)
    axes_arrows(ax, X0, 0.0, 0.08, 90, GREEN, '', xl='x_l', yl='y_l')
    ax.text(X0 + 0.06, 0.09, 'lidar3d_0_laser (yaw +90 deg)', color=GREEN, fontsize=8.5)
    ax.set_xlim(-0.78, 0.82); ax.set_ylim(-0.36, 0.36); ax.set_aspect('equal')
    ax.set_xlabel('x [m] (treadmill frame, +x toward the console)'); ax.set_ylabel('y [m]')
    ax.set_title('Top view: treadmill frame, base_link at the taught pose, supervisor limits', fontsize=10)
    ax.grid(alpha=0.15)
    # ---- side view (heights)
    bx.add_patch(Rectangle((-0.3, -0.16), 0.6, 0.16, fc='#eef2f7', ec=GREY))
    bx.text(0, -0.08, 'treadmill deck (belt surface\n0.16 m above the floor)', ha='center', va='center', fontsize=8)
    bx.add_patch(Rectangle((-0.254, 0.0), 0.508, 0.18, fc='none', ec=BLUE, lw=1.4))
    bx.plot([-0.4, 0.4], [0, 0], color='#333333', lw=1)
    bx.text(-0.4, 0.008, 'z = 0: treadmill frame', fontsize=8, va='bottom')
    bx.plot([-0.25, 0.25], [0.0635, 0.0635], color=BLUE, lw=1, ls='--')
    bx.text(0.27, 0.11, 'base_link z = 0.0635\n(base_height, TF only)', fontsize=8, color=BLUE, va='center')
    bx.plot([0, 0], [0.0635, 0.408], color=GREEN, lw=1)
    bx.plot([-0.05, 0.05], [0.408, 0.408], color=GREEN, lw=2)
    bx.text(0.06, 0.408, 'lidar: 0.3445 m above base_link\n(0.2975 mount + 0.047)', fontsize=8, color=GREEN, va='center')
    bx.set_xlim(-0.4, 0.75); bx.set_ylim(-0.2, 0.5); bx.set_aspect('equal'); bx.axis('off')
    bx.set_title('Side view (heights, metres)', fontsize=10)
    fig.text(0.01, 0.01, 'Teach and hold: with the belt stopped and the robot standing at x0 the localizer captures 20 scans as the reference cloud '
             '(consecutive-scan stillness check < 10 mm / 0.29 deg, quiet IMU); every later scan is registered against it, so the pose is '
             'measured in this ground-fixed frame.', fontsize=8.5, wrap=True)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(out_png, dpi=170)
    if out_pdf:
        fig.savefig(out_pdf)


if __name__ == '__main__':
    main(*sys.argv[1:])
