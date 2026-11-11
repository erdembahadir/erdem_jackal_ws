"""Checks of the disturbance event marker (pytest analysis/disturbance; offline, no ROS)."""
import csv
import io
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mark_events as me  # noqa: E402


def test_labels_and_times(tmp_path):
    p = str(tmp_path / 'r_events.csv')
    t = iter([100.0, 100.5, 101.25, 102.0]); m = iter([5.0, 5.5, 6.25, 7.0])
    n = me.run(p, 'dist_pid_r1', stream=io.StringIO('3\n3o\n\nmy note\n'), out=io.StringIO(),
               clock=lambda: next(t), mono=lambda: next(m))
    rows = list(csv.DictReader(open(p)))
    assert n == 4 and [r['label'] for r in rows] == ['strip_3mm_on', 'strip_3mm_off', 'mark', 'my note']
    assert [float(r['t_wall_s']) for r in rows] == [100.0, 100.5, 101.25, 102.0]
    assert [float(r['t_mono_s']) for r in rows] == [5.0, 5.5, 6.25, 7.0]
    assert all(r['run'] == 'dist_pid_r1' for r in rows)


def test_append_never_overwrites(tmp_path):
    p = str(tmp_path / 'r_events.csv')
    me.run(p, 'r', stream=io.StringIO('6\n'), out=io.StringIO())
    me.run(p, 'r', stream=io.StringIO('10\n10o\n'), out=io.StringIO())
    rows = list(csv.DictReader(open(p)))
    assert [r['seq'] for r in rows] == ['0', '1', '2'] and rows[0]['label'] == 'strip_6mm_on'
    assert open(p).read().count('seq,t_wall_s') == 1                 # one header


def test_offline_only():
    src = open(me.__file__, encoding='utf-8').read()
    for pat in (r'import\s+rclpy', r'from\s+rclpy', r'import\s+socket', r'zenoh', r'requests', r'urllib'):
        assert re.search(pat, src) is None, pat
