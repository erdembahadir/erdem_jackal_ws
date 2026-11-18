"""Item 5: box per-run table, S2 (13 Nov) and 18 Nov: pre-impact y and yaw, localizer latency p95, supervisor events, peak |w_cmd| (0-3 s after the impact), yaw peak-to-peak (EKF yaw, -0.5 .. +4 s),
camera lateral motion (S2: calibrated camera, mean of the hits, paper/data/box_hits.csv; 18 Nov: cam_box18.csv, indicative). Reads extract_runs.csv / extract_impacts.csv. Output: box_runs_s2_18nov.csv"""
import csv, re
import numpy as np
X = list(csv.DictReader(open('extract_runs.csv'))); DET = {r['bag']: {'impacts': []} for r in X}
for r in csv.DictReader(open('extract_impacts.csv')): DET[r.pop('bag')]['impacts'].append({k: (float(v) if k not in ('events',) and v != '' else v) for k, v in r.items()})
PR = {r['label']: r for r in csv.DictReader(open('../../paper/data/runs.csv'))}
BH = list(csv.DictReader(open('../../paper/data/box_hits.csv'))); CAM18 = {r['run']: r for r in csv.DictReader(open('cam_box18.csv'))}
fl = lambda x: float(x) if x not in ('', None) else np.nan
SESSION = {'2026-11-11': 'S1', '2026-11-13': 'S2', '2026-11-18': '18 Nov'}
# last bag of a label wins (paper/scripts/build_dataset.py); earlier bags of the same label are false starts
last = {}
for r in X: last[(r['date'], r['label'])] = r['bag']
# ---------------- box table
rows = []
for r in X:
    l = r['label']
    if not (l.startswith('box25') and r['date'] in ('2026-11-13', '2026-11-18') and last[(r['date'], l)] == r['bag']): continue
    ims = DET[r['bag']]['impacts']; lab_ctrl = ('pidslow' if 'pidslow' in l else r['controller'])
    param = ('PID-slow wn 0.2262 zeta ' + ('0.8' if 'slow08' in l else '1.0')) if 'pidslow' in l else lab_ctrl
    hits = [h for h in BH if h['run'] == l]
    cam = [fl(h['cam_lat_p2p']) for h in hits if h['cam_lat_p2p'] != '']; campk = [fl(h['cam_lat_pk']) for h in hits if h['cam_lat_pk'] != '']
    if r['date'] == '2026-11-18':
        c18 = CAM18[l]; cam_p2p = f"{c18['cam_lat_p2p_mm']} (indicative: axis fitted to lidar y, r {c18['corr_with_lidar_y']}; camera moved, no calibration)"; cam_pk = f"{c18['cam_lat_min_mm']} / {c18['cam_lat_max_mm']}"
    else:
        cam_p2p = f'{np.mean(cam):.1f}' if cam else 'no camera'; cam_pk = f'{np.mean(campk):.1f}' if campk else ''
    ev = r['sup_event_list'] if r.get('sup_event_list') else ''
    rows.append(dict(session=SESSION[r['date']], date=r['date'], label=l, controller=param, n_impacts=len(ims),
                     y_pre_mm_first=round(ims[0]['y_pre_mm'], 1) if ims else '', y_pre_mm_mean=round(np.mean([i['y_pre_mm'] for i in ims]), 1) if ims else '',
                     y_pre_mm_all=' / '.join(f"{i['y_pre_mm']:+.1f}" for i in ims), yaw_pre_deg_first=round(ims[0]['yaw_pre_deg'], 2) if ims else '', yaw_pre_deg_mean=round(np.mean([i['yaw_pre_deg'] for i in ims]), 2) if ims else '',
                     yaw_pre_deg_all=' / '.join(f"{i['yaw_pre_deg']:+.2f}" for i in ims), lat_p95_run_ms=r['lat_p95_ms'], lat_at_impact_ms=' / '.join(f"{i['lat_imp_ms']:.0f}" for i in ims),
                     sup_events=r['sup_events'], fault_any=r['fault_any'], sup_event_list=ev,
                     w_cmd_peak_rads_max=round(max(i['w_cmd_pk'] for i in ims), 3) if ims else '', w_cmd_peak_rads_mean=round(np.mean([i['w_cmd_pk'] for i in ims]), 3) if ims else '',
                     yaw_p2p_deg_max=round(max(i['yaw_p2p_deg'] for i in ims), 2) if ims else '', yaw_p2p_deg_mean=round(np.mean([i['yaw_p2p_deg'] for i in ims]), 2) if ims else '',
                     y_min_mm_all=' / '.join(f"{i['y_min_mm']:+.1f}" for i in ims), y_max_mm_all=' / '.join(f"{i['y_max_mm']:+.1f}" for i in ims),
                     camera='yes' if r['camera'] == '1' else 'no', cam_lat_p2p_mm=cam_p2p, cam_lat_peak_mm=cam_pk))
with open('box_runs_s2_18nov.csv', 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
for r in rows: print(r['session'], f"{r['label']:20s}", r['n_impacts'], 'ypre', r['y_pre_mm_all'], 'yaw', r['yaw_pre_deg_all'], 'lat95', r['lat_p95_run_ms'], 'ev', r['sup_events'], 'wpk', r['w_cmd_peak_rads_max'], 'yawp2p', r['yaw_p2p_deg_mean'], 'cam', r['cam_lat_p2p_mm'][:25])
