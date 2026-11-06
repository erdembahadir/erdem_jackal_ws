"""D1, deadband ramp on the lab floor: breakaway and stop of the wheels against the commanded speed, forward and reverse.
Command: /j100_0948/platform/cmd_vel.  Wheels: platform/joint_states, per side (the two wheels of a side report identical values).
Speed is smoothed with a 0.5 s moving average.  Threshold: mean + 5 std of |that average| at rest (bag start and the end of each 5 s rest, command 0); wheels show small pulses
at rest after the first motion, so a fixed 0.25 mm/s is reported as well.  Breakaway = first crossing that stays above the threshold for at least 1 s.  Stop = end of the last such run on the way down."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from common import *

d, n, t0 = read(D1)
c = d['/j100_0948/platform/cmd_vel']
tc = np.array([t - t0 for t, _ in c]); vc = np.array([m.twist.linear.x for _, m in c]) * 1e3
js = d['/j100_0948/platform/joint_states']
tj = np.array([t - t0 for t, _ in js])
names = js[0][1].name
V = np.array([m.velocity for _, m in js]) * v.WHEEL_R * 1e3
P = np.array([m.position for _, m in js]) * v.WHEEL_R * 1e3
print('joints', names)
print(f'identical within a side: FL=RL {np.array_equal(V[:, 0], V[:, 2])}, FR=RR {np.array_equal(V[:, 1], V[:, 3])}')
L, R = V[:, 0], V[:, 1]
print(f'e-stop {set(m.data for _, m in d["/j100_0948/platform/emergency_stop"])}; command {len(c)} msgs, {tc[0]:.2f}..{tc[-1]:.2f} s, peak {vc.min():+.2f} {vc.max():+.2f} mm/s; w_cmd max {max(abs(m.twist.angular.z) for _, m in c)}')
dp = np.abs(np.diff(P[:, 0])); step = dp[dp > 0].min()
print(f'position step (wheel surface) {step:.4f} mm; velocity step {np.unique(np.round(np.abs(L), 4))[1]:.4f} mm/s; 1 step per 0.5 s = {step / 0.5:.4f} mm/s')
N = 25
sm = lambda x: np.concatenate((np.full(N - 1, 0.0), ma(x, N)))    # newest sample of each average
cj = np.interp(tj, tc, vc)
pos = np.where(vc > 0)[0]; neg = np.where(vc < 0)[0]
seg = {'forward': (tc[pos[0]], tc[pos[-1]], +1), 'reverse': (tc[neg[0]], tc[neg[-1]], -1)}
peak_f = tc[np.where(vc >= vc.max() - 1e-6)[0]]; peak_r = tc[np.where(vc <= vc.min() + 1e-6)[0]]
hold = {'forward': (peak_f[0], peak_f[-1]), 'reverse': (peak_r[0], peak_r[-1])}
rest = (tj < tc[0] - 0.6) | ((tj > seg['forward'][1] + 3.0) & (tj < seg['reverse'][0] - 0.6)) | (tj > seg['reverse'][1] + 3.0)
print(f'rest samples {rest.sum()}: |v| max L {np.abs(L[rest]).max():.3f} R {np.abs(R[rest]).max():.3f} mm/s; nonzero {100 * np.mean(L[rest] != 0):.1f} %')
def runs(mask, tmin=1.0):
    """(first index, last index) of the runs of True lasting at least tmin seconds."""
    e = np.flatnonzero(np.diff(np.concatenate(([0], mask.astype(int), [0]))))
    return [(p, q - 1) for p, q in zip(e[::2], e[1::2]) if tj[q - 1] - tj[p] >= tmin]


for dname, (a, b, sg) in seg.items():
    h0, h1 = hold[dname]
    for side, x in (('left', L), ('right', R)):
        s = sm(x) * sg
        rs = np.abs(s[rest])
        thr5 = rs.mean() + 5 * rs.std()
        for lb, thr in (('mean+5std', thr5), ('fixed 0.25', 0.25)):
            on = s > thr
            up = np.where((tj >= a) & (tj <= h0))[0]
            first = up[np.argmax(on[up])]
            r_up = runs(on & (tj >= a) & (tj <= h0 + 1.0))
            st = r_up[0][0]                         # first crossing that lasts >= 1 s
            r_dn = runs(on & (tj >= h1) & (tj <= b + 1.0))
            en = r_dn[-1][1]                        # end of the last such run on the way down
            print(f'{dname:8s} {side:6s} thr {lb:10s} {thr:.3f} mm/s | first crossing cmd {abs(cj[first]):.2f} (t {tj[first]:.1f}) | breakaway, stays >= 1 s: cmd {abs(cj[st]):.2f} (t {tj[st]:.1f}), run lasts to t {tj[r_up[0][1]]:.1f} | '
                  f'stop: cmd {abs(cj[en]):.2f} (t {tj[en]:.1f}) | breakaway - stop {abs(cj[st]) - abs(cj[en]):+.2f} mm/s')
    idx = np.where((tj >= a) & (tj <= h0))[0]
    print(f'   first nonzero sample after the start of the {dname} ramp: cmd {abs(cj[idx[np.argmax(np.abs(L[idx]) + np.abs(R[idx]) > 0)]]):.2f} mm/s; pulses before breakaway reach {max(np.abs(L[idx[:np.argmax(np.abs(cj[idx]) >= 1.3 if sg < 0 else np.abs(cj[idx]) >= 0.9)]]).max(), 0):.2f} mm/s')
    k = (tj >= a + 12) & (tj <= h0)
    for side, x in (('left', L), ('right', R)):
        print(f'   tracking, {dname} {side}, ramp up above 3 mm/s: wheel = {np.polyfit(cj[k], x[k], 1)[0]:.3f} x cmd {np.polyfit(cj[k], x[k], 1)[1]:+.3f} mm/s, residual std {np.std(x[k] - np.polyval(np.polyfit(cj[k], x[k], 1), cj[k])):.2f}')
k = tj < seg['reverse'][0]
print(f'travel from joint positions: forward half {P[k][-1].mean() - P[k][0].mean():+.1f} mm, end of run {P[-1].mean() - P[0].mean():+.1f} mm; odom yaw-free, no lidar pose in this bag, so wheel slip on the floor cannot be separated from motion')
print(f'ramp rate {np.abs(vc).max() / 60:.3f} mm/s per s: a 0.5 s average adds about {0.5 * np.abs(vc).max() / 60:.2f} mm/s of uncertainty in the command at a crossing')
fig, ax = plt.subplots(2, 1, figsize=(11, 7))
ax[0].plot(tc, vc, color='k', lw=1, label='command'); ax[0].plot(tj, sm(L), lw=0.7, label='left, 0.5 s avg'); ax[0].plot(tj, sm(R), lw=0.7, label='right, 0.5 s avg')
ax[0].set_ylabel('mm/s'); ax[0].set_xlabel('s from bag start'); ax[0].legend(fontsize=8); ax[0].set_title('D1, wheels against the command (lab floor)')
m = (np.abs(cj) < 2.5) & (tj > tc[0])
ax[1].plot(cj[m], ((L + R) / 2)[m], '.', ms=1.5, color='0.6', label='mean of sides, raw'); ax[1].plot(cj[m], sm((L + R) / 2)[m], '.', ms=1.5, color='C0', label='0.5 s avg')
ax[1].plot([-2.5, 2.5], [-2.5, 2.5], 'k:', lw=0.8, label='wheel = command'); ax[1].set_xlabel('command [mm/s]'); ax[1].set_ylabel('wheel [mm/s]'); ax[1].legend(fontsize=8)
fig.tight_layout(); fig.savefig(f'{FIG}/d1_ramp.png', dpi=110)
