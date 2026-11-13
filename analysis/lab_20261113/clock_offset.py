#!/usr/bin/env python3
"""Robot - PC clock offset over one SSH session (PC only; the robot just runs `date`). Run at the START and at the END of the lab day.

    python3 clock_offset.py robot@192.168.1.110 [--n 20]

The robot prints `date +%s.%N` once per request line. Offset = robot - mid(PC send, PC receive), taken at the sample with the
minimum round trip (error bound = RTT / 2); the median of all samples is printed too. Positive = robot clock ahead.
robot_time = pc_time + offset. Method of 11 Nov (+658.0 ms at 18:57, +2.3 ms at 19:51: the PC clock stepped at 19:21).
"""
import argparse
import statistics
import subprocess
import time


def offsets(samples):
    """samples: [(t_send, t_recv, t_robot)] -> (offset at min RTT, +- bound, min RTT, median offset), all in seconds."""
    o = [(tr - 0.5 * (ts + tv), tv - ts) for ts, tv, tr in samples]
    best = min(o, key=lambda p: p[1])
    return best[0], best[1] / 2, best[1], statistics.median(p[0] for p in o)


def measure(host, n=20):
    cmd = ['ssh', '-T', '-o', 'BatchMode=yes', host, 'while read l; do date +%s.%N; done']
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
    out = []
    try:
        for i in range(n + 2):
            ts = time.time()
            p.stdin.write('x\n'); p.stdin.flush()
            line = p.stdout.readline()
            tv = time.time()
            if not line:
                raise RuntimeError('no answer from the robot (ssh failed?)')
            if i >= 2:                                    # the first two absorb the session start
                out.append((ts, tv, float(line)))
            time.sleep(0.05)
    finally:
        p.stdin.close(); p.wait(timeout=5)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('host', help='robot@192.168.1.110')
    ap.add_argument('--n', type=int, default=20)
    a = ap.parse_args(argv)
    s = measure(a.host, a.n)
    off, bound, rtt, med = offsets(s)
    t = time.strftime('%H:%M:%S', time.localtime(s[-1][1]))
    print(f'{t} PC time: robot - PC = {1e3 * off:+.1f} ms (robot ahead if +), +-{1e3 * bound:.1f} ms; min RTT {1e3 * rtt:.1f} ms; '
          f'median of {len(s)} {1e3 * med:+.1f} ms')
    print(f'robot_time = pc_time + {off:.4f} s   (pass --clock-offset {off:.4f} to static_cal.py)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
