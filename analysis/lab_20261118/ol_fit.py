#!/usr/bin/env python3
"""Item 2: open-loop yaw-rate steps yaw_ol_r1 (belt stopped). lateral_excitation.py --open-loop-bag sees one 29 s 'step' because the command topic goes silent
after each 1.0 s burst (no zeros are published) and the base holds the last command for its 0.5 s timeout (the gyro and the wheels stop 0.5 s after the last message,
so the effective step is 1.5 s). Here the command is rebuilt as a zero-order hold with a 0.5 s timeout and the plant (k, T, tau) is fitted per step and per amplitude
with plant_from_window of lateral_excitation.py."""
import sys, csv, numpy as np
sys.path.insert(0, '../lateral'); sys.path.insert(0, '../robot_bringup')
import lateral_excitation as le
P = '/home/erdem/erdem_jackal_data/robot_copy_20261118/bags/run_20261118_154147_yaw_ol_r1'
t_c, w, t_g, gz, t_j, vl, vr = le.read_open_loop_bag(P)
yw = (vr - vl) / le.TRACK
gap = np.where(np.diff(t_c) > 0.5)[0]
starts = [t_c[0]] + [t_c[i + 1] for i in gap]; ends = [t_c[i] for i in gap] + [t_c[-1]]
HOLD = 0.5
tt = np.arange(0, t_g[-1], 0.01); wc = np.zeros_like(tt); lv = []
for s, e in zip(starts, ends):
    lv.append(float(np.median(w[(t_c >= s) & (t_c <= e)])))
    wc[(tt >= s) & (tt < e + HOLD)] = lv[-1]
rows = []
print('step  start   w_cmd   gyro k  T     tau   r2    | wheel-diff k  T  tau | mean gyro/w: 0.4-0.9 s, last 0.3 s of the held step | peak gyro/w')
for i, (s, e, a) in enumerate(zip(starts, ends, lv)):
    g = le.plant_from_window(tt, wc, t_g, gz, s - 1.0, e + HOLD + 2.0)
    wh = le.plant_from_window(tt, wc, t_j, yw, s - 1.0, e + HOLD + 2.0)
    m1 = np.mean(gz[(t_g >= s + 0.4) & (t_g <= s + 0.9)]) / a; m2 = np.mean(gz[(t_g >= e + HOLD - 0.3) & (t_g <= e + HOLD)]) / a
    pk = (gz[(t_g >= s) & (t_g <= e + HOLD)] * np.sign(a)).max() / abs(a)
    rows.append(dict(step=i + 1, t_on=s, w=a, gk=g['k'], gT=g['T'], gtau=g['tau'], gr2=g['r2'], wk=wh['k'], wT=wh['T'], wtau=wh['tau'], g_early=m1, g_late=m2, g_peak=pk, sep=g['separable']))
    print(f'{i+1:3d} {s:7.2f} {a:+.2f}   {g["k"]:.3f} {g["T"]:.2f} {g["tau"]:.2f} {g["r2"]:.2f}  | {wh["k"]:.3f} {wh["T"]:.2f} {wh["tau"]:.2f} | {m1:.3f} {m2:.3f} | {pk:.3f}')
print('\nper amplitude (mean of the two signs):')
for amp in (0.05, 0.1):
    r = [x for x in rows if abs(abs(x['w']) - amp) < 1e-6]
    print(f' |w| {amp}: gyro k {np.mean([x["gk"] for x in r]):.3f} (steps {[round(x["gk"],3) for x in r]}), wheel k {np.mean([x["wk"] for x in r]):.3f}, early {np.mean([x["g_early"] for x in r]):.3f}, late {np.mean([x["g_late"] for x in r]):.3f}, '
          f'T+tau gyro {np.mean([x["gT"]+x["gtau"] for x in r]):.2f} s')
all_ = le.plant_from_window(tt, wc, t_g, gz, starts[0] - 1, ends[-1] + HOLD + 2)
print('all four steps together (gyro):', {k: round(v, 3) if not isinstance(v, bool) else v for k, v in all_.items()})
# gain at the (stable) start vs the end in the same step: how much the gain creeps up during the step
with open('data/yaw_ol_fits.csv', 'w') as f:
    wr = csv.DictWriter(f, fieldnames=list(rows[0])); wr.writeheader(); [wr.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()}) for r in rows]
