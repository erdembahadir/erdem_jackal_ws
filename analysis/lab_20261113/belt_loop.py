#!/usr/bin/env python3
"""Belt loop length from stopwatch times of N revolutions at a known belt speed (robot OFF the belt).

    python3 belt_loop.py 53.1 52.8 53.4 [--revs 5] [--speed 0.278] [--tape 0.737]

length = speed * t / revs, per timing and as the mean. With --tape (tape-measured loop length, m) also the belt speed that the
tape and the timing imply (tape * revs / t) and the percent difference. The tape mark on the belt crossing a fixed point is one
revolution; start the watch at a crossing and stop at the 5th next crossing.
"""
import argparse
import statistics


def loop_lengths(times, revs=5, speed=0.278):
    return [speed * t / revs for t in times]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('times', nargs='+', type=float, help='seconds for `revs` revolutions, one number per timing')
    ap.add_argument('--revs', type=int, default=5)
    ap.add_argument('--speed', type=float, default=0.278, help='belt speed [m/s] (1.0 km/h = 0.278)')
    ap.add_argument('--tape', type=float, default=None, help='tape-measured loop length [m]')
    a = ap.parse_args(argv)
    L = loop_lengths(a.times, a.revs, a.speed)
    for t, l in zip(a.times, L):
        print(f'  {a.revs} rev in {t:.2f} s -> loop length {l:.4f} m')
    m = statistics.mean(L)
    sd = statistics.stdev(L) if len(L) > 1 else float('nan')
    print(f'loop length {m:.4f} m (std {sd:.4f} m, n {len(L)}; timing resolution ~0.3 s -> {100 * 0.3 / statistics.mean(a.times):.1f} %)')
    if a.tape:
        v = a.tape * a.revs / statistics.mean(a.times)
        print(f'tape {a.tape:.4f} m: timing - tape {100 * (m - a.tape) / a.tape:+.1f} %; belt speed implied by tape and timing {v:.4f} m/s '
              f'({3.6 * v:.3f} km/h, console 1.0 km/h = {a.speed:.3f} m/s)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
