#!/usr/bin/env python3
"""Does starting several sim instances at the same time leave one of them without a working ROS /clock?  (the N=3 stall)

usage: python3 startup_race_test.py [K=3] [trials=3] [--serial]
Each trial starts K instances (own ROS domain, Gazebo partition) either all at once, the old behaviour (start lock off, no readiness check), or one after
the other (--serial: start lock and readiness check on, the new behaviour).  After all are up it waits 20 s, probes every instance (/clock advancing and scans
arriving), nudges Gazebo discovery in the ones that fail and probes again, then stops everything.  Prints one line per instance and a summary."""
import os
import sys
import threading
import time

from sim_session import launch, make_env, nudge, probe, start_sim, stop_sim

pos = [a for a in sys.argv[1:] if not a.startswith('--')]
K = int(pos[0]) if pos else 3
TRIALS = int(pos[1]) if len(pos) > 1 else 3
SERIAL = '--serial' in sys.argv
out = os.path.expanduser('~/erdem_jackal_data/baseline_v1/startup_race')
os.makedirs(out, exist_ok=True)
results = []
for trial in range(1, TRIALS + 1):
    envs = [make_env(70 + i, f'race_{i}', os.path.join(out, f't{trial}_i{i}_ros_log')) for i in range(K)]
    sims = [None] * K
    errs = [None] * K

    def go(i):
        try:
            logp = os.path.join(out, f't{trial}_i{i}.log')
            sims[i] = start_sim(logp, envs[i], lock=True, check_ready=True) if SERIAL else launch(logp, envs[i])
        except Exception as e:  # noqa: BLE001
            errs[i] = str(e)

    ths = [threading.Thread(target=go, args=(i,)) for i in range(K)]
    for t in ths:
        t.start()
    for t in ths:
        t.join()
    time.sleep(20)
    for i in range(K):
        if sims[i] is None:
            results.append((trial, i, 'start failed', errs[i], '', 0))
            print(f'trial {trial} inst {i}: start failed: {errs[i]}', flush=True)
            continue
        ok, msg = probe(envs[i], 30)
        fixed = ''
        if not ok:
            nudge(envs[i])
            ok2, msg2 = probe(envs[i], 20)
            fixed = 'fixed by a discovery nudge' if ok2 else 'NOT fixed by the nudge'
        results.append((trial, i, 'ok' if ok else 'NO CLOCK/SCANS', msg, fixed, 1))
        print(f'trial {trial} inst {i}: {"ok" if ok else "FAILED: " + msg}  {fixed}', flush=True)
    for s in sims:
        if s is not None:
            stop_sim(s)
bad = [r for r in results if r[2] != 'ok']
print(f'\n{len(results)} instance starts ({"serial, readiness-checked" if SERIAL else "simultaneous, unchecked"}): {len(bad)} without a working ROS clock/scans; '
      f'{sum(1 for r in bad if r[4].startswith("fixed"))} of them fixed by a discovery nudge')
