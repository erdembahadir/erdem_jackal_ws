#!/usr/bin/env python3
"""paper/data CSVs for the 18 Nov lab and the second review round.

    python3 paper/scripts/import_lab_20261118.py

Copies or converts the outputs of analysis/lab_20261118 and analysis/review_checks into paper/data, so that every
number of the paper still comes from a file under paper/data (provenance rows in paper/README.md). Needs no ROS.

Sources (read-only):
  analysis/lab_20261118/data/yaw_ol_fits.csv      -> data/yaw_ol_belt.csv        (open-loop yaw steps on the belt)
  analysis/lab_20261118/data/box_events.csv       -> data/box_events_1118.csv    (box runs 13 and 18 Nov, pre-impact state)
  analysis/lab_20261118/data/cal3_fit.csv         -> data/cam_static_cal.csv     (static camera plateaus)
  analysis/lab_20261118/data/cal3_fit.txt         -> data/cam_static_fit.csv     (fit summary, parsed)
  analysis/lab_20261118/data/drift_summary.txt    -> data/drift_runs.csv         (drift test A-D, parsed)
  analysis/review_checks/realistic_pareto_*.csv   -> data/realistic_pareto.csv   (equal-noise-budget sweep)
Transcribed from the lab notes (value, source file and section given per row):
  data/belt_speed.csv    tape loop length and revolution timings, analysis/lab_20261118/README.md item 5 (belt_speed.py)
  data/dterm_check.csv   D-term check, analysis/review_checks_20261118b.md item 4
  data/delay_fits.csv    actuator dead-time fits per case, analysis/review_checks_20261118b.md item 1
"""
import csv
import os
import re
import shutil

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WS = os.path.dirname(ROOT)
LAB = os.path.join(WS, 'analysis', 'lab_20261118', 'data')
RC = os.path.join(WS, 'analysis', 'review_checks')
DATA = os.path.join(ROOT, 'data')


def write(name, header, rows):
    with open(os.path.join(DATA, name), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    print(f'{name}: {len(rows)} rows')


# --- straight copies ----------------------------------------------------------------------------------------------
for src, dst in (('yaw_ol_fits.csv', 'yaw_ol_belt.csv'), ('box_events.csv', 'box_events_1118.csv'),
                 ('cal3_fit.csv', 'cam_static_cal.csv')):
    shutil.copy(os.path.join(LAB, src), os.path.join(DATA, dst))
    print(f'{dst}: copied')

# --- camera fit summary (cal3_fit.txt) ----------------------------------------------------------------------------
t = open(os.path.join(LAB, 'cal3_fit.txt')).read()
sim = re.search(r'similarity camera-plane -> lidar: scale ([\d.]+).*?rms residual ([\d.]+) mm', t, re.S)
aff = re.search(r'affine fit \(6 parameters\): rms residual ([\d.]+) mm; camera mm per lidar mm: '
                r'along belt x ([\d.]+), along belt y ([\d.]+)', t)
lev = re.search(r'lever arm: tag (\d+) mm above the belt.*?([\d.]+) mm lateral per degree of roll', t, re.S)
npl = re.search(r'plateaus with lidar: (\d+)', t)
write('cam_static_fit.csv',
      ['n_plateaus', 'sim_scale', 'sim_rms_mm', 'affine_rms_mm', 'cam_per_lidar_x', 'cam_per_lidar_y',
       'tag_height_mm', 'mm_per_deg_roll'],
      [[npl.group(1), sim.group(1), sim.group(2), aff.group(1), aff.group(2), aff.group(3),
        lev.group(1), lev.group(2)]])

# --- drift runs (drift_summary.txt) -------------------------------------------------------------------------------
txt = open(os.path.join(LAB, 'drift_summary.txt')).read().split('\n')
rows = []
for i, line in enumerate(txt):
    m = re.match(r'drift_([A-D])_r(\d)\s+win\s+([\d.]+)s \| EKF y mean\s+([+-][\d.]+) trend ([+-][\d.]+) mm/min '
                 r'sd ([\d.]+) line ([\d.]+) Hz ([\d.]+) mm \| lidar mean\s+([+-][\d.]+) sd ([\d.]+) '
                 r'line ([\d.]+) Hz ([\d.]+)', line)
    if not m:
        continue
    cam = re.search(r'cam mean\s+([+-][\d.]+) sd ([\d.]+) line ([\d.]+) Hz ([\d.]+)', line)
    d = txt[i + 1]
    y = re.search(r'yaw ([+-][\d.]+) deg.*?w_cmd ([+-][\d.]+) mrad/s i_y ([+-][\d.]+) vb ([\d.]+) \| '
                  r'dy ([+-][\d.]+) mm/s dpsi\(k=1\) ([+-][\d.]+)', d)
    eso = re.search(r'dpsi_ESO ([+-][\d.]+)', d)
    pred = re.search(r'predicted y_ss k=1 ([+-][\d.]+)', d)
    rows.append([m.group(1), m.group(2), m.group(3),
                 m.group(4), m.group(6), m.group(7), m.group(8),
                 m.group(9), m.group(10),
                 cam.group(1) if cam else '', cam.group(2) if cam else '', cam.group(4) if cam else '',
                 y.group(1), y.group(2), y.group(4), y.group(5), y.group(6),
                 eso.group(1) if eso else '', pred.group(1), m.group(5)])
rows.sort(key=lambda r: (r[0], r[1]))
write('drift_runs.csv',
      ['cond', 'rep', 'window_s', 'ekf_mean_mm', 'ekf_sd_mm', 'line_hz', 'line_amp_mm', 'lidar_mean_mm',
       'lidar_sd_mm', 'cam_mean_mm', 'cam_sd_mm', 'cam_line_amp_mm', 'yaw_deg', 'w_cmd_mrad_s', 'vb_mps',
       'dy_mm_s', 'dpsi_mrad_s', 'dpsi_eso_mrad_s', 'pred_y_ss_mm', 'trend_mm_min'], rows)

# --- equal noise budget (realistic_pareto_*.csv) ------------------------------------------------------------------
out, head = [], None
for f in sorted(os.listdir(RC)):
    if not f.startswith('realistic_pareto_') or not f.endswith('.csv'):
        continue
    rd = list(csv.reader(open(os.path.join(RC, f))))
    head = head or rd[0]
    out += rd[1:]
write('realistic_pareto.csv', head, out)

# --- transcribed lab records --------------------------------------------------------------------------------------
# analysis/lab_20261118/README.md item 5: loop length by tape, revolution timings with a stopwatch, EKF belt speed
write('belt_speed.csv',
      ['console_kmh', 'loop_m', 'rev_time_s', 'rev_time_sd_s', 'n_rev', 'ekf_mps', 'ekf_source'],
      [['1.0', '2.90', '11.740', '0.060', '5', '0.2690', 'drift runs 18 Nov'],
       ['1.5', '2.90', '7.288', '0.018', '5', '0.4418', 'protocol runs 13 Nov'],
       ['2.0', '2.90', '5.265', '0.024', '4', '', '']])

# analysis/review_checks_20261118b.md item 4: Ms and belt-start peak of the tuned PID with and without the D term
write('dterm_check.csv',
      ['variant', 'kp_1_s', 'ki_1_s2', 'kd_s', 'Ms', 'peak_design_mm', 'peak_real_mm'],
      [['tuned PID', '2.582', '2.582', '0.183', '1.455', '49.8', '47.8'],
       ['tuned PID, kd 0.09', '2.582', '2.582', '0.09', '1.635', '', '48.3'],
       ['tuned PID, no D', '2.582', '2.582', '0', '1.887', '', '48.7'],
       ['best PI at the bound', '', '', '0', '1.455', '69.5', '70.1']])

# analysis/review_checks_20261118b.md item 1: fitted actuator dead time per case against the model's 0.08 s
write('delay_fits.csv',
      ['case', 'T_v_s', 'T_w_s', 'model_cmd_to_meas_s', 'note'],
      [['design nominal', '0.08', '0.00', '0.08', 'lateral channel clamped, conservative'],
       ['design steps', '0.08', '0.08', '0.08', 'at the clamp boundary'],
       ['design sysid_upper', '0.10', '0.10', '0.10', 'unclamped, sets the bound'],
       ['S1 floor', '0.025', '0.08', '0.08', 'model 55 ms pessimistic'],
       ['S1 floor, cross-correlation', '0.066', '0.08', '0.08', 'model 14 ms pessimistic'],
       ['belt, comparison runs', '0.06', '0.00', '0.08', 'not a design case']])
