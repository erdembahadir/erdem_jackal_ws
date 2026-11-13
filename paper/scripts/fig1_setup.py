#!/usr/bin/env python3
"""Fig. 1: experimental setup. Photos are placeholders until provided (see paper/README.md); the schematic is drawn here."""
import matplotlib.patches as mp
from figcommon import MM, plt, placeholder, save

fig = plt.figure(figsize=(190 * MM, 70 * MM))
a1 = fig.add_axes([0.0, 0.0, 0.32, 1.0]); a2 = fig.add_axes([0.34, 0.0, 0.32, 1.0]); a3 = fig.add_axes([0.70, 0.05, 0.30, 0.9])
placeholder(a1, '(a) PHOTO NEEDED\nthe treadmill with the robot on the belt,\nconsole / hood, safety tether,\nOAK-D on its tripod behind')
placeholder(a2, '(b) PHOTO NEEDED\nthe robot: Jackal, Hesai XT32 lidar,\nrobot tag (ID 0), box 300x120x25 mm\nlaid lengthwise on the left track')
ax = a3
ax.add_patch(mp.Rectangle((-0.75, -0.25), 1.5, 0.5, fc='0.85', ec='k', lw=0.6))           # belt (0.50 m wide, about 1.5 m visible)
ax.add_patch(mp.Rectangle((0.75, -0.35), 0.15, 0.7, fc='0.6', ec='k', lw=0.6)); ax.text(0.83, 0.42, 'hood /\nconsole', ha='center', fontsize=6)
ax.add_patch(mp.Rectangle((-0.224, -0.215), 0.508, 0.43, fc='#ffe9a8', ec='k', lw=0.8)); ax.text(0.03, 0.0, 'robot', ha='center', va='center', fontsize=7)
ax.add_patch(mp.Circle((0.03, 0.0), 0.05, fc='none', ec='k', lw=0.6)); ax.text(0.03, -0.09, 'lidar', ha='center', fontsize=5)
ax.add_patch(mp.Rectangle((-0.2, 0.17), 0.28, 0.035, fc='#c49a6c', ec='k', lw=0.5)); ax.text(-0.06, 0.27, 'box (left track)', ha='center', fontsize=5)
ax.annotate('', xy=(-0.65, -0.32), xytext=(-0.35, -0.32), arrowprops=dict(arrowstyle='->', lw=0.8)); ax.text(-0.5, -0.38, 'belt motion', ha='center', fontsize=6)
ax.annotate('', xy=(0.4, 0.0), xytext=(0.03, 0.0), arrowprops=dict(arrowstyle='->', lw=0.8, color='b')); ax.text(0.42, 0.02, 'x', color='b', fontsize=7)
ax.annotate('', xy=(0.03, 0.22), xytext=(0.03, 0.0), arrowprops=dict(arrowstyle='->', lw=0.8, color='b')); ax.text(0.05, 0.13, 'y', color='b', fontsize=7)
ax.plot([-1.25], [0.0], marker='s', color='k'); ax.text(-1.25, 0.07, 'OAK-D', ha='center', fontsize=6)
ax.plot([-0.9], [0.35], marker='s', color='g', ms=4); ax.text(-0.9, 0.40, 'ref. tag ID 3', ha='center', fontsize=5, color='g')
ax.set_xlim(-1.4, 1.0); ax.set_ylim(-0.5, 0.55); ax.set_aspect('equal'); ax.axis('off'); ax.set_title('(c) top view (schematic)', fontsize=7)
save(fig, 'fig1_setup')
