#!/usr/bin/env python3
"""Fig. B.1: actuator and lateral plant fits with residuals. (a), (b) linear channel, v_cmd -> mean wheel speed with the FOPDT fit
(sysid_fits.csv / sysid_traces.csv, build_dataset.sysid_fits): one 26 Oct sysid step recording and the 11 Nov floor step recording; (c) lateral plant,
w_cmd -> gyro z with the identified k, T, tau (plant_id.csv; lateral_trace.csv) over a 20 s window of a tuned-PID protocol run. Bottom row: measured - model."""
import numpy as np
from figcommon import DOUBLE, MM, fl, plt, rd, save

fits = {r['recording']: r for r in rd('sysid_fits.csv')}
tr = rd('sysid_traces.csv')
lat = rd('lateral_trace.csv')
pid = next(r for r in rd('plant_id.csv') if r['label'] == lat[0]['label'])
LIN = (('sysid_linear_steps_20261026_161009', '(a) 26 Oct, sysid steps'), ('sysid_linear_steps_20261111_121022', '(b) 11 Nov, floor steps'))
LAT_WIN = (20.0, 40.0)               # s after the belt start

fig, axs = plt.subplots(2, 3, figsize=(DOUBLE * MM, 75 * MM), layout='constrained', sharex='col', gridspec_kw={'height_ratios': [2, 1]})
for j, (rec, title) in enumerate(LIN):
    rows = [r for r in tr if r['recording'] == rec]
    t, u, y, m = (np.array([fl(r[c]) for r in rows]) for c in ('t_s', 'v_cmd', 'v_wheel', 'v_model'))
    fz = fits[rec]
    ax = axs[0, j]
    ax.plot(t, u, color='0.55', lw=0.7, label='$v_{cmd}$')
    ax.plot(t, y, color='#1f77b4', lw=0.8, label='wheel speed')
    ax.plot(t, m, color='#d62728', lw=0.8, ls='--', label='FOPDT fit')
    ax.set_title(title, loc='left')
    ax.text(0.30, 0.03, f'$K$ {fl(fz["K"]):.3f}, $\\tau_m$ {fl(fz["tau_s"]):.3f} s\n$T$ {fl(fz["T_s"]):.3f} s, fit {fl(fz["fit_pct"]):.0f} %',
            transform=ax.transAxes, va='bottom', fontsize=7)
    ax.set_ylabel('speed [m/s]')
    axs[1, j].plot(t, (y - m) * 1e3, color='0.3', lw=0.6)
    axs[1, j].set_ylabel('residual [mm/s]')
    axs[1, j].set_xlabel('time [s]')
axs[0, 1].legend(frameon=False, loc='upper left', fontsize=7)
t, w, g, m = (np.array([fl(r[c]) for r in lat]) for c in ('t_s', 'w_cmd', 'gyro_z', 'model'))
k = (t >= LAT_WIN[0]) & (t <= LAT_WIN[1])
ax = axs[0, 2]
ax.plot(t[k], g[k] * 1e3, color='#9ecae1', lw=0.5, label='gyro z')
ax.plot(t[k], w[k] * 1e3, color='0.2', lw=0.8, label='$\\omega_{cmd}$')
ax.plot(t[k], m[k] * 1e3, color='#d62728', lw=1.0, ls='--', label='fit')
ax.set_title('(c) yaw rate, tuned PID run', loc='left')
ax.text(0.02, 0.97, f'$k$ {fl(pid["k"]):.2f}, lag {fl(pid["tau"]) + fl(pid["T"]):.2f} s, $R^2$ {fl(pid["r2"]):.2f}', transform=ax.transAxes, va='top', fontsize=7)
ax.set_ylim(-60, 50)
ax.set_ylabel('yaw rate [mrad/s]')
ax.legend(frameon=False, loc='lower center', ncol=3, fontsize=7, handlelength=1.2, columnspacing=0.8)
axs[1, 2].plot(t[k], (g[k] - m[k]) * 1e3, color='0.3', lw=0.6)
axs[1, 2].set_ylabel('residual [mrad/s]')
axs[1, 2].set_xlabel('time from the belt start [s]')
save(fig, 'figB_sysid')
