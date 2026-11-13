#!/usr/bin/env python3
"""Event marker for the disturbance test: press Enter, get a host timestamp and a label in a CSV. PC only; no ROS, no
network (nothing on the robot network), standard library only.

    python3 mark_events.py --run dist_pid_r1          # -> ~/erdem_jackal_data/disturbance/dist_pid_r1_events.csv

Type a label and press Enter (or just Enter for "mark"). Shortcuts:
    3 / 6 / 10      -> strip_3mm_on  / strip_6mm_on  / strip_10mm_on     (strip placed at the front of the belt)
    3o / 6o / 10o   -> strip_3mm_off / strip_6mm_off / strip_10mm_off    (rear person: the strip left the belt)
    s               -> belt_start,   x -> console_stop,   a -> abort
    b               -> box_drop (the box lies on the belt),   k -> key_pulled,   r -> recentred,   e -> reengaged   (box block)
    v1.5 etc.       -> written as typed (belt speed change, random-speed runs)
anything else is written as typed. Ctrl-D or Ctrl-C ends it.

Columns: seq, t_wall_s (time.time(), the PC wall clock = the t_wall_s base of record_oakd.py frames.csv), t_mono_s
(time.monotonic(), the base of frames.csv t_host_mono_s), iso_local (readable), run, label. The time is taken right after
Enter. The file is appended to (a restart never overwrites) and flushed + fsynced after every line. The robot bags are on
the robot clock: note `chronyc tracking` on both machines once (as for the OAK-D video).
"""
import argparse
import csv
import datetime
import os
import sys
import time

SHORT = {'3': 'strip_3mm_on', '6': 'strip_6mm_on', '10': 'strip_10mm_on',
         '3o': 'strip_3mm_off', '6o': 'strip_6mm_off', '10o': 'strip_10mm_off',
         's': 'belt_start', 'x': 'console_stop', 'a': 'abort', 'b': 'box_drop', 'k': 'key_pulled', 'r': 'recentred',
         'e': 'reengaged', '': 'mark'}
COLS = ['seq', 't_wall_s', 't_mono_s', 'iso_local', 'run', 'label']


def label_of(text):
    t = text.strip()
    return SHORT.get(t, t)


def run(path, run_label, stream=sys.stdin, out=sys.stdout, clock=time.time, mono=time.monotonic):
    new = not os.path.isfile(path) or os.path.getsize(path) == 0
    seq = 0
    if not new:
        with open(path) as f:
            seq = sum(1 for _ in csv.DictReader(f))
    with open(path, 'a', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(COLS)
        while True:
            try:
                line = stream.readline()
            except KeyboardInterrupt:
                break
            if line == '':                                   # EOF (Ctrl-D)
                break
            tw, tm = clock(), mono()
            lab = label_of(line)
            w.writerow([seq, f'{tw:.6f}', f'{tm:.6f}', datetime.datetime.fromtimestamp(tw).isoformat(timespec='milliseconds'),
                        run_label, lab])
            f.flush(); os.fsync(f.fileno())
            print(f'  #{seq} {datetime.datetime.fromtimestamp(tw).strftime("%H:%M:%S.%f")[:-3]}  {lab}', file=out, flush=True)
            seq += 1
    return seq


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--run', required=True, help='run label, e.g. dist_pid_r1')
    ap.add_argument('--out', default=os.path.expanduser('~/erdem_jackal_data/disturbance'))
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, f'{a.run}_events.csv')
    print(f'{a.run}: Enter = mark; 3/6/10 = strip on, 3o/6o/10o = strip off, s = belt start, x = console stop, a = abort, b = box drop, k = key pulled, r = recentred, e = reengaged; '
          f'Ctrl-D ends.  -> {path}', flush=True)
    try:
        n = run(path, a.run)
    except KeyboardInterrupt:
        n = None
    print(f'\nclosed {path}' + (f' ({n} events in the file)' if n is not None else ''))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
