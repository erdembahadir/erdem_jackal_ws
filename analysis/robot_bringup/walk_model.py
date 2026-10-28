# 1-D ground-frame model: x' = v_robot - v_belt.  Fault at t=0 (dropout: alarm at hold_time 0.5; limit: alarm at 0).
# Robot walks at v0 until T_walk, then ramps at r.  Key pulled at alarm + t_r, belt decelerates at a_key.  Actuator lag ignored.
import numpy as np
FRONT, REAR = 0.416, 0.476     # margins at x0 = 0.03 (robot 0.508 long, belt 1.40)
def run(v0, T, r, t_r, a_key, alarm=0.5, dt=0.005):
    x = vr = 0.0; vr = v0; xmin = xmax = 0.0
    for i in range(int(20/dt)):
        t = i*dt
        vb = v0 if t < alarm + t_r else max(0.0, v0 - a_key*(t - alarm - t_r))
        vr = v0 if t < T else max(0.0, v0 - r*(t - T))
        x += (vr - vb)*dt; xmin = min(xmin, x); xmax = max(xmax, x)
    return xmax, -xmin
for a_key in (0.14, 0.3, 0.5):
  print(f'--- key decel {a_key} m/s^2: worst over belt 0.278..0.5 m/s; cells = forward / rearward excursion [m] (limits {FRONT} / {REAR})')
  for T, r in ((3.0, 0.5), (2.0, 0.5), (1.5, 0.14), (2.0, 0.14), (3.0, 0.14)):
    row = []
    for t_r in (0.5, 1.0, 2.0, 3.0):
        f = max(run(v, T, r, t_r, a_key)[0] for v in (0.278, 0.3, 0.4, 0.5))
        b = max(run(v, T, r, t_r, a_key)[1] for v in (0.278, 0.3, 0.4, 0.5))
        mark = '!' if f > FRONT or b > REAR else ' '
        row.append(f'{f:.2f}/{b:.2f}{mark}')
    print(f'walk {T:.1f} s ramp {r:.2f}:  key after ' + '  '.join(f'{t}s: {c}' for t, c in zip((0.5,1,2,3), row)))
