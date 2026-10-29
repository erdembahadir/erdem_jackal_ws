#!/usr/bin/env python3
"""Timing of one lidar pose through the loop on the real robot (28 Oct, robot configuration), with the measured latencies.
Sources: lab_results_20261026.md (cloud receive - stamp 102 ms), lab_results_20261028.md sec. 7 (localizer latency 43 ms mean),
G2c LidarPose receive - stamp 152 ms (median), analysis/lab_20261028 (lidar describes stamp + 0.19 s; wheel speed lags the
command 0.080 s), latency_v1.2/latency_hops.md (SIM: estimate age at the controller 4-6 ms, twist_mux 0.2 ms, platform update
0-20 ms), supervisor tests (< 1 ms), sysid 26 Oct.

  python3 timing.py <out.png> [out.pdf]
"""
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

C = {'lidar': '#1baf7a', 'est': '#eda100', 'ctl': '#eb6834', 'plat': '#2a78d6', 'sim': '#9e9e9e', 'mark': '#c0392b'}
lanes = ['Hesai frame (scan)', 'cloud to localizer', 'lidar_localizer (GICP)', 'treadmill_ekf [100 Hz]',
         'controller_node [50 Hz]', 'supervisor -> twist_mux', 'platform update [50 Hz]', 'wheels (actuator)']


def main(out_png, out_pdf=None):
    fig, ax = plt.subplots(figsize=(12.5, 4.8))
    y = {n: len(lanes) - i for i, n in enumerate(lanes)}
    bar = lambda lane, t0, t1, c, txt, **k: (ax.barh(y[lane], t1 - t0, left=t0, height=0.55, color=c, alpha=0.85, **k),
                                              ax.text(t1 + 4, y[lane], txt, va='center', fontsize=8.5))
    bar('Hesai frame (scan)', 0, 100, C['lidar'], 'one 100 ms rotation; header stamp = PC receive time of the first packet')
    bar('cloud to localizer', 100, 102, C['lidar'], 'cloud received stamp + 102 ms (26 Oct)')
    bar('lidar_localizer (GICP)', 102, 145, C['lidar'], 'registration + publish ~43 ms; LidarPose received stamp + 152 ms (G2c median)')
    for t in range(0, 300, 10):
        ax.plot([t, t], [y['treadmill_ekf [100 Hz]'] - 0.25, y['treadmill_ekf [100 Hz]'] + 0.25], color=C['est'], lw=1)
    ax.annotate('', xy=(190, y['treadmill_ekf [100 Hz]'] + 0.33), xytext=(152, y['treadmill_ekf [100 Hz]'] + 0.33),
                arrowprops=dict(arrowstyle='->', color=C['mark']))
    ax.text(150, y['treadmill_ekf [100 Hz]'] + 0.45, 'pose waits 38 ms until the state reaches stamp + 0.19 s, then fused (offset 0.19)',
            fontsize=8.5, color=C['mark'])
    ax.plot([0, 0], [0.4, 8.6], color=C['mark'], ls=':', lw=1)
    ax.plot([190, 190], [0.4, 8.6], color=C['mark'], ls=':', lw=1)
    ax.text(192, 0.45, 'time the pose describes on the wheel/IMU line (stamp + 0.19 s)', fontsize=8, color=C['mark'])
    for t in range(0, 300, 20):
        ax.plot([t + 6, t + 6], [y['controller_node [50 Hz]'] - 0.25, y['controller_node [50 Hz]'] + 0.25], color=C['ctl'], lw=1.5)
    ax.text(300, y['controller_node [50 Hz]'], 'cycle after the fusion uses the corrected estimate (estimate age 4-6 ms, SIM)', fontsize=8.5, va='center')
    bar('supervisor -> twist_mux', 206, 207.2, C['ctl'], 'event-driven < 1 ms (test) + mux 0.2 ms (SIM)')
    bar('platform update [50 Hz]', 207.2, 217, C['sim'], '0-20 ms until the next update (mean 9-11 ms, SIM)')
    bar('wheels (actuator)', 217, 287, C['plat'], 'dead time + lag: wheel speed follows cmd_vel ~0.08 s later (robot, G2 / sysid)')
    ax.set_yticks([y[n] for n in lanes]); ax.set_yticklabels(lanes, fontsize=9)
    ax.set_xlabel('time after the lidar header stamp [ms] (robot PC clock)')
    ax.set_xlim(-5, 520); ax.set_ylim(0.3, 8.8)
    ax.grid(axis='x', alpha=0.2)
    ax.set_title('One lidar pose through the loop on the robot (robot configuration since 28 Oct). Grey = measured in the simulator only.',
                 fontsize=10)
    fig.tight_layout()
    fig.savefig(out_png, dpi=170)
    if out_pdf:
        fig.savefig(out_pdf)


if __name__ == '__main__':
    main(*sys.argv[1:])
