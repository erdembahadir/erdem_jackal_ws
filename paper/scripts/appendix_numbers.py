"""Macros for the appendices (called from make_numbers.main via appendix_numbers(put)). Every value is read from a data file, a config file or a
source file; the source is named next to each value."""
import csv
import glob
import json
import os
import re

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, 'data')
WS = os.path.dirname(ROOT)
SRC = os.path.join(WS, 'src', 'treadmill')
MATLAB = os.path.expanduser('~/treadmill_matlab')
GT = os.path.expanduser('~/erdem_jackal_data/ground_truth')


def rd(name):
    return list(csv.DictReader(open(os.path.join(DATA, name))))


def fl(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return np.nan


def mlist(path, name):
    """Numeric row vector `NAME = [a b c];` of a MATLAB source file."""
    m = re.search(re.escape(name) + r'\s*=\s*\[([^\]]*)\]', open(path).read())
    return [float(v) for v in m.group(1).replace(',', ' ').split()]


def mscalar(path, name):
    m = re.search(re.escape(name) + r'\s*=\s*([-+0-9.eE]+)\s*;', open(path).read())
    return float(m.group(1))


def cpp_default(path, name):
    """Default of declare_parameter("name", value) in a C++ node."""
    m = re.search(r'declare_parameter\("' + re.escape(name) + r'",\s*([-+0-9.eE]+)\)', open(path).read())
    return float(m.group(1))


def hpp_default(path, name):
    """Member default `double name = value;` / `int name = value;` in a C++ header."""
    m = re.search(r'(?:double|int)\s+' + re.escape(name) + r'\s*=\s*([-+0-9.eE]+);', open(path).read())
    return float(m.group(1))


def appendix_numbers(put):
    import yaml
    # ---------------------------------------------------------------- A: camera
    cal = json.load(open(os.path.join(GT, 'T_cam_treadmill.json')))
    K = np.array(cal['K'])
    put('CamFx', K[0, 0], '{:.0f}'); put('CamFy', K[1, 1], '{:.0f}')
    intr = json.load(open(glob.glob(os.path.join(GT, 'box25_adrc_r2_oakd', 'intrinsics.json'))[0]))
    w, h = intr.get('width'), intr.get('height')
    if w and h:
        put('CamResW', str(int(w))); put('CamResH', str(int(h)))
    nz = cal['noise']
    put('CamCalFrames', str(int(cal['frames']))); put('CamCalFramesTag', str(int(nz['frames_with_tag'])))
    put('CamCalStdX', nz['pos_std_mm_cam_xyz'][0], '{:.1f}'); put('CamCalStdY', nz['pos_std_mm_cam_xyz'][1], '{:.1f}')
    put('CamCalStdZ', nz['pos_std_mm_cam_xyz'][2], '{:.0f}'); put('CamCalStdDeg', nz['angle_std_deg'], '{:.1f}')
    put('CamDistM', float(np.linalg.norm(cal['t_cam_treadmill_m'])), '{:.1f}')     # camera to reference tag [m]
    tp = os.path.join(WS, 'docs', 'ground_truth', 'tagpose.py')
    src = open(tp).read()
    put('CamMovedMm', float(re.search(r'MOVED_MM, MOVED_DEG = ([0-9.]+), ([0-9.]+)', src).group(1)), '{:.0f}')
    put('CamMovedDeg', float(re.search(r'MOVED_MM, MOVED_DEG = ([0-9.]+), ([0-9.]+)', src).group(2)), '{:.1f}')
    # exposure: the runs of the camera comparison (13 Nov, treadmill frame) and the 11 Nov runs without a manual lock
    cl = rd('cam_lidar.csv')
    ex = {r['label']: json.load(open(os.path.join(GT, r['label'] + '_oakd', 'summary.json'))).get('exposure') for r in cl}
    m = {re.search(r'manual (\d+) us ISO (\d+)', e or '').groups() if re.search(r'manual (\d+) us ISO (\d+)', e or '') else None for e in ex.values()}
    assert len(m) == 1 and None not in m, m
    (eu, iso), = m
    put('CamExposureUs', eu); put('CamIso', iso)
    nolock = [os.path.basename(os.path.dirname(p)) for p in glob.glob(f'{GT}/*_oakd/summary.json')
              if not os.path.basename(os.path.dirname(p)).startswith('calib') and 'manual' not in str(json.load(open(p)).get('exposure'))]
    put('NCamNoLock', str(len(nolock)))
    found = [100 * fl(r['cam_found']) for r in cl]
    put('CamFoundLo', min(found), '{:.0f}'); put('CamFoundHi', max(found), '{:.0f}')
    # ---------------------------------------------------------------- B: system identification
    sf = {r['recording']: r for r in rd('sysid_fits.csv')}
    oct_ = [r for k, r in sf.items() if '20261026' in k]; nov = [r for k, r in sf.items() if '20261111' in k][0]
    put('SysOctTauLo', min(fl(r['tau_s']) for r in oct_), '{:.3f}'); put('SysOctTauHi', max(fl(r['tau_s']) for r in oct_), '{:.3f}')
    put('SysOctTLo', min(fl(r['T_s']) for r in oct_), '{:.3f}'); put('SysOctTHi', max(fl(r['T_s']) for r in oct_), '{:.3f}')
    put('SysNovTau', fl(nov['tau_s']), '{:.3f}'); put('SysNovT', fl(nov['T_s']), '{:.3f}')
    put('SysNovSum', fl(nov['tau_s']) + fl(nov['T_s']), '{:.3f}')
    put('SysOctSumLo', min(fl(r['tau_s']) + fl(r['T_s']) for r in oct_), '{:.3f}'); put('SysOctSumHi', max(fl(r['tau_s']) + fl(r['T_s']) for r in oct_), '{:.3f}')
    put('SysFitLo', min(fl(r['fit_pct']) for r in sf.values()), '{:.0f}'); put('SysFitHi', max(fl(r['fit_pct']) for r in sf.values()), '{:.0f}')
    mt = [r for r in rd('sysid_matlab_20261026.csv') if r['recording'].startswith('sysid_linear_steps')]
    put('SysMatTauLo', min(fl(r['tau_m_s']) for r in mt), '{:.3f}'); put('SysMatTauHi', max(fl(r['tau_m_s']) for r in mt), '{:.3f}')
    put('SysMatTLo', min(fl(r['T_s']) for r in mt), '{:.2f}'); put('SysMatTHi', max(fl(r['T_s']) for r in mt), '{:.2f}')
    tj = json.load(open(os.path.join(DATA, 'timing_floor_20261111.json')))
    put('FloorCmdWheelS', tj['lags']['cmd->wheel']['lag'], '{:.3f}'); put('FloorCmdImuS', tj['lags']['cmd->imu']['lag'], '{:.3f}')
    put('FloorCmdLidS', tj['lags']['cmd->lidar_point']['lag'], '{:.3f}')
    pdl = {round(f, 1): d for f, c, d in tj['phase_delay_wheel_lidar_point']}
    put('FloorPdThree', 1e3 * pdl[0.3], '{:+.0f}'); put('FloorPdFive', 1e3 * pdl[0.5], '{:+.0f}'); put('FloorPdEight', 1e3 * pdl[0.8], '{:+.0f}')
    put('FloorQSpreadMs', 1e3 * float(re.search(r'robust spread ([0-9.]+) s', tj['criteria']['Q']['detail']).group(1)), '{:.0f}')
    put('FloorFrameMs', float(re.search(r'frame interval ([0-9.]+)', tj['criteria']['S']['detail']).group(1)), '{:.2f}')
    pi = [r for r in rd('plant_id.csv') if r['group'] in ('pid', 'pidbase', 'smc') and r['label'].startswith('proto')]
    put('NPlantRuns', str(len(pi)))
    put('PlantRtwoLo', min(fl(r['r2']) for r in pi), '{:.2f}'); put('PlantRtwoHi', max(fl(r['r2']) for r in pi), '{:.2f}')
    put('PlantKLo', min(fl(r['k']) for r in pi), '{:.2f}'); put('PlantKHi', max(fl(r['k']) for r in pi), '{:.2f}')
    lt = rd('lateral_trace.csv')
    p = next(r for r in rd('plant_id.csv') if r['label'] == lt[0]['label'])
    put('LatTraceK', fl(p['k']), '{:.2f}'); put('LatTraceLag', fl(p['tau']) + fl(p['T']), '{:.2f}'); put('LatTraceRtwo', fl(p['r2']), '{:.2f}')
    lv = os.path.join(WS, 'analysis', 'lateral', 'lateral_validation.py'); s = open(lv).read()
    put('PlantTMaxS', 0.40, '{:.1f}')    # lateral_validation.plant_id: np.arange(0.0, 0.42, 0.02) -> dead time grid 0 .. 0.40 s
    assert 'np.arange(0.0, 0.42, 0.02)' in s and '(0.0, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.7)' in s
    put('PlantTauMaxS', 0.7, '{:.1f}')
    # ---------------------------------------------------------------- C: tuning and Ms
    pt = os.path.join(MATLAB, 'design', 'pid_tuning_amax', 'pid_tuning_amax.m'); ts = os.path.join(MATLAB, 'design', 'pid_tuning_amax', 'tune_smc_adrc.m')
    r_ = mlist(pt, 'C.r'); td = mlist(pt, 'C.Td'); lam = mlist(ts, 'C.lam'); rat = mlist(ts, 'C.ratio')
    put('SweepRLo', min(r_), '{:.2f}'); put('SweepRHi', max(r_), '{:.1f}'); put('SweepRN', str(len(r_)))
    put('SweepTdLo', min(td), '{:.2f}'); put('SweepTdHi', max(td), '{:.1f}'); put('SweepTdN', str(len(td)))
    put('SweepLamLo', min(lam), '{:.1f}'); put('SweepLamHi', max(lam), '{:.1f}'); put('SweepLamN', str(len(lam)))
    put('SweepRatLo', min(rat), '{:.0f}'); put('SweepRatHi', max(rat), '{:.0f}'); put('SweepRatN', str(len(rat)))
    put('SweepNbis', f'{mscalar(pt, "C.nbis"):.0f}'); put('SweepVmax', mscalar(pt, 'C.v_max'), '{:.1f}')
    put('SmcQFrac', 0.8, '{:.1f}')     # tune_smc_adrc.m mk(): q_x = 0.8 K_x
    assert "'q_x', 0.8 * K" in open(ts).read()
    sm = os.path.join(MATLAB, 'simulink', 'tools', 'sk_smc_params.m')
    if os.path.isfile(sm) and re.search(r'k_x\s*=\s*([0-9.]+)', open(sm).read()):
        put('SmcKs', float(re.search(r'k_x\s*=\s*([0-9.]+)', open(sm).read()).group(1)), '{:.2f}')
    ac = open(os.path.join(MATLAB, 'simulink', 'comparison', 'sk_actuator_cases.m')).read() if os.path.isfile(os.path.join(MATLAB, 'simulink', 'comparison', 'sk_actuator_cases.m')) \
        else open(glob.glob(os.path.join(MATLAB, '**', 'sk_actuator_cases.m'), recursive=True)[0]).read()
    up = [float(v) for v in re.search(r"'sysid_upper', @\(P\) lag\(P, ([0-9.]+), ([0-9.]+), ([0-9.]+), ([0-9.]+)\)", ac).groups()]
    stp = [float(v) for v in re.search(r"'steps', +@\(P\) lag\(P, ([0-9.]+), ([0-9.]+), ([0-9.]+), ([0-9.]+)\)", ac).groups()]
    put('LagUpTau', up[0], '{:.3f}'); put('LagUpT', up[1], '{:.2f}')
    put('LagStepVTau', stp[0], '{:.3f}'); put('LagStepVT', stp[1], '{:.2f}'); put('LagStepWTau', stp[2], '{:.3f}'); put('LagStepWT', stp[3], '{:.2f}')
    sw = [r for r in rd('sysid_matlab_20261026.csv') if r['recording'].startswith('sysid_sine_sweep')]
    put('LagNomVTau', float(np.mean([fl(r['tau_m_s']) for r in sw])), '{:.3f}'); put('LagNomVT', float(np.mean([fl(r['T_s']) for r in sw])), '{:.2f}')
    yo = [r for r in rd('sysid_matlab_20261026.csv') if r['recording'].startswith('sysid_yaw_osc') and r['output'] == 'w_imu'][0]
    put('LagNomWTau', fl(yo['tau_m_s']), '{:.3f}'); put('LagNomWT', fl(yo['T_s']), '{:.2f}')
    pr = os.path.join(MATLAB, 'simulink', 'params_robot.m')
    put('McuDelayS', mscalar(pr, 'P.sens.mcu_delay'), '{:.2f}')
    put('DesignNoiseMm', 1e3 * mscalar(pr, 'P.lidar.noise_xy'), '{:.1f}')
    log = open(os.path.join(MATLAB, 'design', 'pid_tuning_amax', 'robustness', 'run_all.log')).read()
    c = re.search(r'CALIBRATED: noise_xy ([0-9.]+) mm, wander_x ([0-9.]+) mm \(wander_y ([0-9.]+) mm, tau ([0-9.]+) s\): robot PID x RMS ([0-9.]+) mm '
                  r'\(target ([0-9.]+)-([0-9.]+)\), v_cmd std ([0-9.]+) mm/s \(robot ([0-9.]+)\)', log)
    put('RealNoiseMm', float(c.group(1)), '{:.1f}'); put('RealWanderXMm', float(c.group(2)), '{:.2f}'); put('RealWanderYMm', float(c.group(3)), '{:.2f}')
    put('RealWanderTauS', float(c.group(4)), '{:.1f}'); put('RealXRmsMm', float(c.group(5)), '{:.2f}')
    put('RealXRmsTargetLo', float(c.group(6)), '{:.1f}'); put('RealXRmsTargetHi', float(c.group(7)), '{:.1f}')
    put('RealCmdStd', float(c.group(8)), '{:.1f}'); put('RealCmdStdRobot', float(c.group(9)), '{:.1f}')
    put('LinDtMs', 10, '{:.0f}')        # simulink/README.md "Linear analysis": linearized at a 10 ms rate
    assert '10 ms rate' in open(os.path.join(MATLAB, 'simulink', 'README.md')).read()
    # ---------------------------------------------------------------- D: supervisor
    ctl = os.path.join(SRC, 'erdem_treadmill_control')
    rs = yaml.safe_load(open(os.path.join(ctl, 'config', 'control_robot.yaml')))['safety_supervisor']['ros__parameters']
    cs = yaml.safe_load(open(os.path.join(ctl, 'config', 'control.yaml')))['safety_supervisor']['ros__parameters']
    node = os.path.join(ctl, 'src', 'safety_supervisor_node.cpp'); bar = os.path.join(ctl, 'include', 'erdem_treadmill_control', 'barrier.hpp')
    b = rs['barrier']
    put('BarTd', b['t_d'], '{:.2f}'); put('BarAbrake', b['a_brake'], '{:.1f}'); put('BarDmin', b['d_min'], '{:.2f}')
    mg = cs['margins']
    put('MarXWarn', mg['x_warn'], '{:.2f}'); put('MarXEstop', mg['x_estop'], '{:.2f}')
    put('MarYWarnMm', 1e3 * mg['y_warn'], '{:.0f}'); put('MarYEstopMm', 1e3 * mg['y_estop'], '{:.0f}')
    put('WatchdogS', cs['watchdog'], '{:.1f}')
    put('FaultWalkS', rs['fault_walk_time'], '{:.1f}'); put('FaultRampDecel', rs['fault_ramp_decel'], '{:.1f}')
    put('BeltStopSpeed', cpp_default(node, 'belt_stop_speed'), '{:.2f}'); put('BeltStopTime', cpp_default(node, 'belt_stop_time'), '{:.1f}')
    put('EstMaxAgeS', float(re.search(r'est_\.valid && \(t - est_time_\)\.seconds\(\) < ([0-9.]+)', open(node).read()).group(1)), '{:.1f}')
    put('LatBarDead', cpp_default(node, 'barrier.lateral_t_dead'), '{:.2f}'); put('LatBarTau', cpp_default(node, 'barrier.lateral_tau_w'), '{:.2f}')
    for nm, key, f_ in (('LatBarAw', 'a_w', '{:.0f}'), ('LatBarHold', 'hold', '{:.2f}'), ('LatBarGainMax', 'gain_max', '{:.2f}'), ('LatBarGainMin', 'gain_min', '{:.2f}'),
                        ('LatBarHorizon', 'horizon', '{:.0f}'), ('LatBarNCand', 'n_cand', '{:.0f}')):
        put(nm, hpp_default(bar, key), f_)
    lat_dmin = re.search(r'double d_min = ([0-9.]+);\s*// \[m\] footprint to side edge', open(bar).read())
    put('LatBarDminMm', 1e3 * float(lat_dmin.group(1)), '{:.0f}')
    lm = rs['limits']
    put('VMaxSup', lm['v_max'], '{:.1f}'); put('VMinSup', lm['v_min'], '{:.1f}'); put('WMaxSup', lm['w_max'], '{:.1f}'); put('AMaxSup', lm['a_max'], '{:.1f}')
    put('HeadingKp', rs['heading_kp'], '{:.1f}')
    for nm, prof in (('Base', 'baseline'), ('Tuned', 'tuned')):         # normal-operation limits of the two profiles (supervisor)
        L_ = yaml.safe_load(open(os.path.join(ctl, 'config', 'profiles', prof + '.yaml')))['safety_supervisor']['ros__parameters']['limits']
        put(f'{nm}VMax', L_['v_max'], '{:.1f}'); put(f'{nm}AMax', L_['a_max'], '{:.1f}')
    # ---------------------------------------------------------------- E: box method
    bh = open(os.path.join(WS, 'analysis', 'disturbance', 'box_hits_20261113.py')).read()
    put('HitSearchS', float(re.search(r'HIT_G, HIT_SEARCH = [0-9.]+, ([0-9.]+)', bh).group(1)), '{:.0f}')
    put('HitMergeS', 0.5, '{:.1f}'); assert "th - hits[-1]['hit'] < 0.5" in bh
    put('SetWinS', float(re.search(r'W_OSC, W_CMD, W_TILT, W_SET = [0-9.]+, [0-9.]+, [0-9.]+, ([0-9.]+)', bh).group(1)), '{:.0f}')
    dr = open(os.path.join(WS, 'analysis', 'disturbance', 'drops.py')).read()
    e = re.search(r'def imu_events\(t, az, hi=([0-9.]+), min_sep=([0-9.]+), gap=([0-9.]+), hp_s=([0-9.]+)\)', dr)
    put('LaySigma', float(e.group(1)), '{:.0f}'); put('LayGapS', float(e.group(3)), '{:.0f}'); put('HpWinS', float(e.group(4)), '{:.0f}')
    H = rd('box_hits.csv')
    put('NHitsAll', str(len(H))); put('NHitsExcl', str(sum(1 for x in H if not x['group'])))
    # ---------------------------------------------------------------- extra values for the appendix prose
    put('CamTagPx', 0.1 * K[0, 0] / float(np.linalg.norm(cal['t_cam_treadmill_m'])), '{:.0f}')        # tag edge in pixels at the reference distance
    bd = open(os.path.join(ROOT, 'scripts', 'build_dataset.py')).read()
    put('CamOffsetUsedMs', 1e3 * float(re.search(r'CAM_OFFSET_13NOV = ([-0-9.]+)', bd).group(1)), '{:.0f}')
    tr = rd('sysid_traces.csv')
    put('SysOctVmax', max(abs(fl(r['v_cmd'])) for r in tr if '20261026' in r['recording']), '{:.1f}')
    put('SysNovVmax', max(abs(fl(r['v_cmd'])) for r in tr if '20261111' in r['recording']), '{:.1f}')
    bl = open(os.path.join(WS, 'analysis', 'actuator_battery', 'battery_lag.py')).read()
    g1 = re.search(r'for T in np\.arange\(0\.0, ([0-9.]+), ([0-9.]+)\)', bl); g2 = re.search(r'for tau in np\.arange\(([0-9.]+), ([0-9.]+), [0-9.]+\)', bl)
    put('SysGridTMax', float(g1.group(1)), '{:.2f}'); put('SysGridDtMs', 1e3 * float(g1.group(2)), '{:.0f}')
    put('SysGridTauLo', float(g2.group(1)), '{:.2f}'); put('SysGridTauMax', float(g2.group(2)), '{:.2f}')
    assert '(0.0, 0.001, 0.002, 0.003, 0.005, 0.008)' in s
    put('PlantDbMaxMrad', 8, '{:.0f}')    # lateral_validation.plant_id deadband grid 0 .. 0.008 rad/s (asserted above)
    pts = open(pt).read()
    v = re.search(r'(\d+) seeds x (\d+) lag cases x ([0-9.]+) / ([0-9.]+) km/h', pts)
    put('ValSeeds', v.group(1)); put('ValCases', v.group(2)); put('ValKmhA', v.group(3)); put('ValKmhB', v.group(4))
    put('BeltRampDesign', float(re.search(r'\(([0-9.]+) m/s\^2 ramp\)', pts).group(1)), '{:.1f}')
    assert 'b0 + 8 <= x["hit"] <= b1 - 4' in bh and '(min(lay) - 5.0, min(lay) - 1.0)' in bh
    put('HitBeltStartS', 8, '{:.0f}'); put('HitBeltEndS', 4, '{:.0f}'); put('BaseLoS', 5, '{:.0f}'); put('BaseHiS', 1, '{:.0f}')
    dl = sorted({float(r['delta']) for r in rd('sim_lag.csv')})
    st = np.diff(dl)
    put('LagGridStepMs', 1e3 * float(np.min(st)), '{:.0f}')
    i = int(np.argmax(st))
    put('LagGapLoMs', 1e3 * (dl[i] + float(np.min(st))), '{:.0f}'); put('LagGapHiMs', 1e3 * (dl[i + 1] - float(np.min(st))), '{:.0f}')   # delays not computed
    put('BSCapS', float(re.search(r'BS_CAP_S = ([0-9.]+)', bd).group(1)), '{:.0f}'); put('BSMinS', float(re.search(r'BS_MIN_S = ([0-9.]+)', bd).group(1)), '{:.0f}')
    bc = rd('bs_cut.csv')
    pk = [fl(r['peak_after_start_s']) for r in bc if np.isfinite(fl(r['peak_after_start_s']))]
    put('BSPeakTimeMax', max(pk), '{:.1f}')
    assert max(pk) < float(re.search(r'BS_MIN_S = ([0-9.]+)', bd).group(1))      # every belt-start peak lies inside the shortest admitted window
    put('NBsNone', str(sum(1 for r in bc if not np.isfinite(fl(r['bs_x_peak_cut_mm'])))))
    # ADRC gains identified from the logged controller states (adrc_gains.csv) against the configured ones
    ag = rd('adrc_gains.csv')
    put('AdrcWcIdLo', min(fl(r['wc_x_est']) for r in ag), '{:.3f}'); put('AdrcWcIdHi', max(fl(r['wc_x_est']) for r in ag), '{:.3f}')
    put('AdrcWoIdLo', min(fl(r['wo_x_est']) for r in ag), '{:.2f}'); put('AdrcWoIdHi', max(fl(r['wo_x_est']) for r in ag), '{:.2f}'); put('NAdrcRuns', str(len(ag)))
    # proto_adrc_10_r3 steady x RMS: offset still decaying (steady_x.csv)
    sx = {r['label']: r for r in rd('steady_x.csv')}
    r3 = sx['proto_adrc_10_r3']
    put('AdrcRthreeRms', fl(r3['ss_x_rms_mm']), '{:.1f}'); put('AdrcRthreeMean', fl(r3['ss_x_mean_mm']), '{:+.1f}'); put('AdrcRthreeStd', fl(r3['ss_x_std_mm']), '{:.1f}')
    put('AdrcRthreeTrend', fl(r3['ss_x_trend_mm_s']), '{:+.2f}'); put('AdrcRthreeStartOff', fl(r3['bs_settled_x_mm']), '{:+.1f}')
    oth = [fl(sx[k]['ss_x_mean_mm']) for k in sx if k != 'proto_adrc_10_r3' and sx[k]['kind'] == 'protocol']
    put('ProtoMeanOthLo', min(oth), '{:+.1f}'); put('ProtoMeanOthHi', max(oth), '{:+.1f}')
    sd = [fl(sx[k]['ss_x_std_mm']) for k in sx if sx[k]['kind'] == 'protocol']
    put('ProtoStdLo', min(sd), '{:.1f}'); put('ProtoStdHi', max(sd), '{:.1f}')
    so = [fl(sx[k]['ss_x_std_mm']) for k in sx if sx[k]['kind'] == 'protocol' and k != 'proto_adrc_10_r3']
    put('ProtoStdOthLo', min(so), '{:.1f}'); put('ProtoStdOthHi', max(so), '{:.1f}')
    # belt-speed estimate around the belt start (vb_beltstart.csv): final level and rise time per run, spread between runs
    import collections
    V = collections.defaultdict(list)
    for r in rd('vb_beltstart.csv'):
        V[(r['kind'], r['label'])].append((fl(r['t_s']), fl(r['vb_mps'])))
    for kind, nm in (('protocol', 'Proto'), ('fast', 'Fast')):
        tr = {k[1]: np.array(v) for k, v in V.items() if k[0] == kind}
        lev = {k: a[a[:, 0] >= 10, 1].mean() for k, a in tr.items()}
        t90 = [a[np.argmax(a[:, 1] >= 0.9 * lev[k]), 0] for k, a in tr.items()]
        put(f'Vb{nm}Lo', 3.6 * min(lev.values()), '{:.2f}'); put(f'Vb{nm}Hi', 3.6 * max(lev.values()), '{:.2f}')
        put(f'Vb{nm}TninetyLo', min(t90), '{:.1f}'); put(f'Vb{nm}TninetyHi', max(t90), '{:.1f}'); put(f'NVb{nm}', str(len(tr)))
        g = sorted(set(np.round(np.concatenate([a[:, 0] for a in tr.values()]), 3)))
        M = np.array([np.interp(g, a[:, 0], a[:, 1]) for a in tr.values()])
        k = (np.array(g) >= 0) & (np.array(g) <= 5)
        put(f'Vb{nm}SpreadMms', 1e3 * float(np.max(M[:, k].max(0) - M[:, k].min(0))), '{:.0f}')
    # campaign timeline (item counts from the data folders)
    runs = rd('runs.csv')
    put('NSysidRec', str(len({r['recording'] for r in rd('sysid_matlab_20261026.csv')})))
    dev = [p_ for p_ in glob.glob(os.path.expanduser('~/erdem_jackal_data/bags/run_2026*')) if os.path.isdir(p_) and not re.search(r'run_2026111[13]', p_)]
    put('NDevRuns', str(len(dev))); put('NDevDays', str(len({re.search(r'run_(\d{8})', p_).group(1) for p_ in dev})))
    put('NSweepDesigns', str(len(rd('sim_sweeps_ms1455.csv'))))
    sl = rd('sim_lag.csv')
    put('NLagDelays', str(len({r['delta'] for r in sl}))); put('NLagCases', str(len({r['lag_case'] for r in sl})))
    put('NGzRuns', str(len(glob.glob(os.path.expanduser('~/erdem_jackal_data/protocol_gz*/*/metrics.txt')))))
    put('NRunsSone', str(sum(1 for r in runs if r['date'] == '2026-11-11'))); put('NRunsStwo', str(sum(1 for r in runs if r['date'] == '2026-11-13')))
    put('NRunsPostReboot', str(sum(1 for r in runs if 'reboot' in r['zed_body_tracking'])))
    bt = 0.0
    for r in runs:
        m_ = re.search(r'^ belt ([\d.]+)-([\d.]+) s', open(os.path.expanduser(f"~/erdem_jackal_data/{r['bag']}.quicklook.txt")).read(), re.M)
        bt += float(m_.group(2)) - float(m_.group(1))
    put('BeltTimeMin', bt / 60.0, '{:.0f}')
    ql = open(os.path.join(WS, 'analysis', 'robot_bringup', 'quicklook.py')).read()
    q = re.search(r'steady window: belt start \+ (\d+) s \.\. belt stop - (\d+) s', ql)
    put('QlSteadyStartS', q.group(1)); put('QlSteadyEndS', q.group(2))
    put('QlBsWinS', re.search(r'belt-start x peak \(first (\d+) s after the start\)', ql).group(1))
    Y = rd('ysteps.csv')
    zz = [fl(r[k]) for r in Y if r['group'] in ('pid', 'smc', 'adrc') for k in ('out_zeta', 'back_zeta') if np.isfinite(fl(r[k]))]
    put('YstepZetaLo', min(zz), '{:.2f}'); put('YstepZetaHi', max(zz), '{:.2f}'); put('NYsteps', str(len(zz)))
    # ---------------------------------------------------------------- box statistics by selection (review item 10): all hits, first impact of each run,
    # impacts that started in normal state (supervisor normal at the laying, no earlier fault), and run-level means (one point per run)
    import make_numbers as mn
    from scipy.stats import mannwhitneyu
    HH = [h for h in rd('box_hits.csv') if h['group'] in ('fast', 'slow')]
    sels = (('All', lambda h: True), ('First', lambda h: h['k'] == '1'), ('Normal', lambda h: h['normal_lay'] == '1'))
    for nm, f_ in sels:
        F = [h for h in HH if h['group'] == 'fast' and f_(h)]; S = [h for h in HH if h['group'] == 'slow' and f_(h)]
        put(f'Sel{nm}NF', str(len(F))); put(f'Sel{nm}NS', str(len(S)))
        put(f'Sel{nm}RunsF', str(len({h['run'] for h in F}))); put(f'Sel{nm}RunsS', str(len({h['run'] for h in S})))
        for key, kn in (('w_pk', 'W'), ('yaw_p2p', 'Y')):
            mf, ms, q, lo, hi = mn.cluster_boot(F, S, key)
            put(f'Sel{nm}{kn}Ratio', q); put(f'Sel{nm}{kn}Lo', lo); put(f'Sel{nm}{kn}Hi', hi)
        a, b_ = sum(h['fault_d'] == '1' for h in F), sum(h['fault_d'] == '1' for h in S)
        put(f'Sel{nm}FaultF', f'{a}/{len(F)}'); put(f'Sel{nm}FaultS', f'{b_}/{len(S)}'); put(f'Sel{nm}FaultP', mn.fisher(a, len(F), b_, len(S)), '{:.3f}')
        put(f'Sel{nm}Separated', 'yes' if min(fl(h['w_pk']) for h in F) > max(fl(h['w_pk']) for h in S) else 'no')
    runs_ = sorted({h['run'] for h in HH}); grp = {h['run']: h['group'] for h in HH}
    for key, kn in (('w_pk', 'W'), ('yaw_p2p', 'Y')):
        rmean = {r: float(np.mean([fl(h[key]) for h in HH if h['run'] == r])) for r in runs_}
        F = [v for r, v in rmean.items() if grp[r] == 'fast']; S = [v for r, v in rmean.items() if grp[r] == 'slow']
        put(f'RunLvl{kn}Ratio', np.mean(F) / np.mean(S)); put(f'RunLvl{kn}P', float(mannwhitneyu(F, S, alternative='two-sided', method='exact').pvalue), '{:.3f}')
        put(f'RunLvl{kn}Separated', 'yes' if min(F) > max(S) else 'no')
        put(f'RunLvl{kn}FastMin', min(F), '{:.3f}' if kn == 'W' else '{:.2f}'); put(f'RunLvl{kn}SlowMax', max(S), '{:.3f}' if kn == 'W' else '{:.2f}')
    nsr = len({h['run'] for h in HH if h['group'] == 'slow'})
    put('ZeroFaultUpper', 100 * (1 - 0.05 ** (1 / nsr)), '{:.0f}'); put('ZeroFaultRuns', str(nsr))      # one-sided 95 % upper bound for 0 faults in nsr runs

    # ---------------------------------------------------------------- controllers as run on the robot (merged configs) and equivalent linear feedback
    C = ctrl_params()
    t, b = C['tuned'], C['baseline']
    lam, Kx = t['smc']['lam_x'], t['smc']['q_x'] + t['smc']['k_x'] / t['smc']['phi_x']
    put('EqSmcKp', lam + Kx, '{:.3f}'); put('EqSmcKi', lam * Kx, '{:.3f}')
    wc, wo = t['adrc']['wc_x'], t['adrc']['wo_x']
    b1, b0, pp = wo ** 2 + 2 * wo * wc, wc * wo ** 2, 2 * wo + wc      # C(s) = (b1 s + b0) / (s (s + p)), derived from eq. (8) with x0 = 0
    put('EqAdrcBone', b1, '{:.3f}'); put('EqAdrcBzero', b0, '{:.4f}'); put('EqAdrcP', pp, '{:.3f}')
    put('EqAdrcKp', b1 / pp, '{:.3f}'); put('EqAdrcKi', b0 / pp, '{:.4f}'); put('EqAdrcTf', 1.0 / pp, '{:.3f}')
    pd = t['pid']
    put('PidDN', pd['d_N'], '{:.0f}'); put('PidDTau', (pd['kd_x'] / pd['kp_x']) / pd['d_N'], '{:.3f}')
    put('BasePidKp', b['pid']['kp_x'], '{:.1f}'); put('BasePidKi', b['pid']['ki_x'], '{:.1f}')
    put('EqPidKpRatio', pd['kp_x'] / (b1 / pp), '{:.1f}'); put('EqPidKiRatio', pd['ki_x'] / (b0 / pp), '{:.0f}')


def ctrl_params():
    """controller_node parameters as loaded on the robot: control.yaml < control_robot.yaml < profiles/<profile>.yaml (control_robot.launch.py)."""
    import copy
    import yaml
    cfg = os.path.join(SRC, 'erdem_treadmill_control', 'config')
    ld = lambda f: yaml.safe_load(open(os.path.join(cfg, f)))['controller_node']['ros__parameters']

    def merge(a, b_):
        a = copy.deepcopy(a)
        for k, v in b_.items():
            a[k] = merge(a[k], v) if isinstance(v, dict) and isinstance(a.get(k), dict) else v
        return a
    base = merge(ld('control.yaml'), ld('control_robot.yaml'))
    out = {p: merge(base, ld(os.path.join('profiles', p + '.yaml'))) for p in ('tuned', 'baseline')}
    for p in out:            # the shared logic parameters of smc.* / adrc.* follow pid.* (test_smc_config.py)
        out[p]['sup'] = yaml.safe_load(open(os.path.join(cfg, 'profiles', p + '.yaml')))['safety_supervisor']['ros__parameters']['limits']
    return out
