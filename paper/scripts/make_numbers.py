#!/usr/bin/env python3
"""tex/numbers.tex from paper/data/*.csv: every number in the text comes from here (\\newcommand macros; no hand-copied numbers).

    python3 paper/scripts/make_numbers.py
"""
import csv
import os
from math import comb

import numpy as np
from scipy.stats import mannwhitneyu

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, 'data')
N = {}


def rd(name):
    return list(csv.DictReader(open(os.path.join(DATA, name))))


def fl(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return np.nan


def put(name, value, fmt='{:.1f}'):
    assert name.isalpha(), name
    N[name] = value if isinstance(value, str) else fmt.format(value)


def fisher(a, na, b, nb):
    tot = a + b; n = na + nb
    pr = lambda k: comb(na, k) * comb(nb, tot - k) / comb(n, tot)
    p0 = pr(a)
    return sum(pr(k) for k in range(max(0, tot - nb), min(na, tot) + 1) if pr(k) <= p0 + 1e-12)


def cluster_boot(F, S, key, B=20000, seed=1):
    rng = np.random.default_rng(seed)
    grp = lambda H: [[fl(h[key]) for h in H if h['run'] == r] for r in sorted({h['run'] for h in H})]
    Fr, Sr = grp(F), grp(S)
    mf, ms = np.mean(sum(Fr, [])), np.mean(sum(Sr, []))
    Q = []
    for _ in range(B):
        a = sum((Fr[i] for i in rng.integers(0, len(Fr), len(Fr))), []); b = sum((Sr[i] for i in rng.integers(0, len(Sr), len(Sr))), [])
        Q.append(np.mean(a) / max(np.mean(b), 1e-12))
    lo, hi = np.percentile(Q, [2.5, 97.5])
    return mf, ms, mf / ms, lo, hi


def word(s):
    return ''.join(c for c in s.title() if c.isalpha())


def main():
    runs = rd('runs.csv'); hits = [h for h in rd('box_hits.csv') if h['group'] in ('fast', 'slow')]
    # ---- counts
    put('NRunsTotal', str(len(runs))); put('NRunsBox', str(sum(1 for r in runs if r['kind'] == 'box' and r['date'] == '2026-11-13')))
    put('NRunsProtocol', str(sum(1 for r in runs if r['kind'] == 'protocol'))); put('NRunsRand', str(sum(1 for r in runs if r['kind'] == 'rand')))
    # ---- box block: primary (steering / yaw), with and without smc_r4
    for suffix, excl in (('', None), ('NoSmcFour', 'box25_smc_r4')):
        F = [h for h in hits if h['group'] == 'fast' and h['run'] != excl]; S = [h for h in hits if h['group'] == 'slow']
        put('BoxHitsFast' + suffix, str(len(F))); put('BoxHitsSlow' + suffix, str(len(S)))
        put('BoxRunsFast' + suffix, str(len({h['run'] for h in F}))); put('BoxRunsSlow' + suffix, str(len({h['run'] for h in S})))
        for key, nm, f_ in (('w_pk', 'Wpk', '{:.3f}'), ('w_rms', 'Wrms', '{:.3f}'), ('yaw_p2p', 'Yaw', '{:.2f}'), ('v_pk', 'Vpk', '{:.3f}')):
            mf, ms, q, lo, hi = cluster_boot(F, S, key)
            a = [fl(h[key]) for h in F]; b = [fl(h[key]) for h in S]
            put(f'Box{nm}Fast{suffix}', mf, f_); put(f'Box{nm}Slow{suffix}', ms, f_)
            put(f'Box{nm}Ratio{suffix}', q); put(f'Box{nm}RatioLo{suffix}', lo); put(f'Box{nm}RatioHi{suffix}', hi)
            put(f'Box{nm}Cliff{suffix}', float(np.mean(np.sign(np.subtract.outer(a, b)))), '{:+.2f}')
            p = float(mannwhitneyu(a, b, alternative='two-sided', method='exact').pvalue)
            put(f'Box{nm}P{suffix}', '<0.001' if p < 0.001 else f'{p:.3f}')
        rf = {h['run'] for h in F}; rs = {h['run'] for h in S}
        rr = {r['label']: r for r in runs if r['date'] == '2026-11-13'}
        fk = sum(int(rr[x]['box_fault_run']) for x in rf); sk = sum(int(rr[x]['box_fault_run']) for x in rs)
        put('BoxFaultRunsFast' + suffix, f'{fk}/{len(rf)}'); put('BoxFaultRunsSlow' + suffix, f'{sk}/{len(rs)}'); put('BoxFaultRunP' + suffix, fisher(fk, len(rf), sk, len(rs)), '{:.3f}')
        fh = sum(int(h['fault_d']) for h in F); sh = sum(int(h['fault_d']) for h in S)
        put('BoxFaultHitsFast' + suffix, f'{fh}/{len(F)}'); put('BoxFaultHitsSlow' + suffix, f'{sh}/{len(S)}'); put('BoxFaultHitP' + suffix, fisher(fh, len(F), sh, len(S)), '{:.3f}')
    # ---- protocol runs at 1.0 km/h (tuned profile), per controller: medians
    for c in ('pid', 'smc', 'adrc', 'pidbase'):
        rr = [r for r in runs if r['kind'] == 'protocol' and r['controller'] == c]
        for key, nm, f_ in (('bs_x_peak_mm', 'BeltStart', '{:.0f}'), ('x_out_overshoot_pct', 'XOvershoot', '{:.0f}'), ('stop_x_peak_mm', 'Stop', '{:.0f}'),
                            ('ss_x_rms_mm', 'SteadyX', '{:.1f}'), ('steady_vcmd_std_mms', 'VcmdStd', '{:.1f}'), ('y_out_overshoot_pct', 'YOvershootOut', '{:.0f}'),
                            ('y_back_overshoot_pct', 'YOvershootBack', '{:.0f}')):
            v = [fl(r[key]) for r in rr if np.isfinite(fl(r.get(key)))]
            if v:
                put(f'Proto{word(c)}{nm}', float(np.median(v)), f_); put(f'Proto{word(c)}{nm}Min', min(v), f_); put(f'Proto{word(c)}{nm}Max', max(v), f_)
        put(f'Proto{word(c)}N', str(len(rr)))
        fr = [r for r in runs if r['kind'] == 'fast' and r['controller'] == c]
        if fr:
            put(f'Fast{word(c)}BeltKmh', 3.6 * fl(fr[0]['belt_speed_est_mps']), '{:.2f}')
            put(f'Fast{word(c)}BeltStart', fl(fr[0]['bs_x_peak_mm']), '{:.0f}')
        rn = [r for r in runs if r['kind'] == 'rand' and r['controller'] == c and r['label'].endswith('_r1')]
        if rn:
            r0 = rn[0]                     # same range for all: the part of the speed-change window with the console target <= 2.5 km/h
            put(f'Rand{word(c)}XRms', fl(r0['rand_le25_x_rms_mm'])); put(f'Rand{word(c)}XPeak', fl(r0['rand_le25_x_peak_mm']), '{:+.0f}')
            put(f'Rand{word(c)}VcmdStd', fl(r0['rand_le25_vcmd_std_mms']), '{:.0f}'); put(f'Rand{word(c)}Seconds', fl(r0['rand_le25_s']), '{:.0f}')
            put(f'Rand{word(c)}XRmsAll', fl(r0['rand_x_rms_mm'])); put(f'Rand{word(c)}KmhMaxTarget', fl(r0['rand_kmh_max_target']))
            if np.isfinite(fl(r0.get('rand_gt25_x_rms_mm'))):
                put(f'Rand{word(c)}AboveXRms', fl(r0['rand_gt25_x_rms_mm'])); put(f'Rand{word(c)}AboveXPeak', fl(r0['rand_gt25_x_peak_mm']), '{:+.0f}')
                put(f'Rand{word(c)}AboveSeconds', fl(r0['rand_gt25_s']), '{:.0f}')
    fb = [3.6 * fl(r['belt_speed_est_mps']) for r in runs if r['kind'] == 'fast']
    put('FastBeltKmh', float(np.median(fb)), '{:.2f}'); put('FastBeltSetKmh', '1.5')
    pb = [3.6 * fl(r['belt_speed_est_mps']) for r in runs if r['kind'] == 'protocol' and np.isfinite(fl(r['belt_speed_est_mps']))]
    put('ProtoBeltKmh', float(np.median(pb)), '{:.2f}')
    put('RandCapKmh', '2.5')
    # ---- lateral validation
    ys = rd('ysteps.csv')
    for c in ('pid', 'smc', 'adrc'):
        rr = [r for r in ys if r['group'] == c]
        put(f'Lat{word(c)}Wn', float(np.median([fl(r['out_wn']) for r in rr] + [fl(r['back_wn']) for r in rr])), '{:.2f}')
        put(f'Lat{word(c)}Zeta', float(np.median([fl(r['out_zeta']) for r in rr] + [fl(r['back_zeta']) for r in rr])), '{:.2f}')
    pi = [r for r in rd('plant_id.csv') if r['group'] in ('pid', 'pidbase', 'smc') and r['label'].startswith('proto')]
    put('PlantK', float(np.median([fl(r['k']) for r in pi])), '{:.2f}'); put('PlantTau', float(np.median([fl(r['tau']) for r in pi])), '{:.2f}')
    # ---- localizer timing over 13 Nov
    d13 = [r for r in runs if r['date'] == '2026-11-13' and np.isfinite(fl(r['latency_p95_ms']))]
    put('LatencyFirst', fl(sorted(d13, key=lambda r: r['time_utc'])[0]['latency_p95_ms']), '{:.0f}')
    put('LatencyLateMax', max(fl(r['latency_p95_ms']) for r in d13 if r['zed_body_tracking'].startswith('ON')), '{:.0f}')
    sm4 = [r for r in runs if r['label'] == 'box25_smc_r4'][0]
    put('SmcFourAge', fl(sm4['pose_age_med_ms']), '{:.0f}'); put('SmcFourBeltStart', fl(sm4['bs_x_peak_ql'] if 'bs_x_peak_ql' in sm4 else sm4['bs_x_peak_mm_ql']), '{:.0f}')
    # ---- simulation (design): tuned PID row of the Pareto table (Ms 1.455, a_max 1.9)
    sp = [r for r in rd('sim_pareto.csv') if r['controller'] == 'PID' and r['a_max'] == '1.90' and r['Ms_limit'] == '1.455']
    if sp:
        put('SimPidPeak', fl(sp[0]['peak_mm_10']), '{:.1f}'); put('SimPidCmdStd', fl(sp[0]['cmd_v_std_mms']), '{:.2f}')
    # command noise: three sources, same window (std of v_cmd in the 20 s before the first protocol step)
    #   design noise model (the tuning sweep, pid_tuning_amax_table.csv), realistic noise model (robustness/noise_check.csv: lidar white 0.8 mm + wander), hardware (protocol runs)
    nz = {r['controller']: r for r in rd('sim_noise_realistic.csv')}
    tp = nz.get('tuned PID Ms 1.455')
    hw = float(np.median([fl(r['vcmd_std_steady_mms']) for r in runs if r['kind'] == 'protocol' and r['controller'] == 'pid']))
    hwb = float(np.median([fl(r['vcmd_std_steady_mms']) for r in runs if r['kind'] == 'protocol' and r['controller'] == 'pidbase']))
    put('HwPidCmdStd', hw); put('HwPidbaseCmdStd', hwb)
    if tp:
        put('SimPidCmdStdRealWorst', fl(tp['cmd_v_std_wc_mms'])); put('SimPidCmdStdRealNominal', fl(tp['cmd_v_std_nominal_mms']))
        put('HwOverRealWorst', hw / fl(tp['cmd_v_std_wc_mms'])); put('HwOverRealNominal', hw / fl(tp['cmd_v_std_nominal_mms']))
    if sp:
        put('SimPidCmdStdDesign', fl(sp[0]['cmd_v_std_mms']), '{:.2f}'); put('HwOverDesign', hw / fl(sp[0]['cmd_v_std_mms']))
    # design sweeps at Ms 1.455 (sim_sweeps_ms1455.csv): best reachable peak per controller and the chosen designs; realistic noise for SMC / ADRC
    sw = rd('sim_sweeps_ms1455.csv')
    for c in ('pid', 'pi', 'smc', 'adrc'):
        rr = [r for r in sw if r['controller'] == c]
        put(f'Sweep{word(c)}BestPeak', min(fl(r['peak_mm']) for r in rr), '{:.0f}')
        ch = [r for r in rr if r['chosen'] == '1'][0]
        put(f'Sweep{word(c)}ChosenPeak', fl(ch['peak_mm']), '{:.0f}'); put(f'Sweep{word(c)}ChosenStd', fl(ch['cmd_v_std_mms']), '{:.2f}')
        put(f'Sweep{word(c)}MinStd', min(fl(r['cmd_v_std_mms']) for r in rr), '{:.2f}')
    for r in rd('sim_noise_realistic_smc_adrc.csv') + [tp] if tp else []:
        c = {'tuned SMC Ms 1.455': 'smc', 'tuned ADRC Ms 1.455': 'adrc', 'tuned PID Ms 1.455': 'pid'}[r['controller']]
        put(f'Real{word(c)}Peak', fl(r['peak_wc_mm']), '{:.0f}'); put(f'Real{word(c)}Std', fl(r['cmd_v_std_wc_mms']))
    # lag sensitivity (Fig. 8a; sim_lag.csv + sim_lag_smc_adrc.csv, same plant grid): worst Ms over the nominal and slowest lag cases against the added delay;
    #   delay where it first reaches 2.0 (linear interpolation) and the first delay with an unstable closed loop in either case
    lg = [r for r in rd('sim_lag.csv') if r['ff_tau'] == '0.3'] + rd('sim_lag_smc_adrc.csv')
    for src, c in (('tuned', 'pid'), ('robot', 'pidbase'), ('smc', 'smc'), ('adrc', 'adrc')):
        rr = [r for r in lg if r['ctrl'] == src and r['lag_case'] in ('nominal', 'sysid_upper')]
        ds = sorted({fl(r['delta']) for r in rr if r['lag_case'] == 'sysid_upper'} & {fl(r['delta']) for r in rr if r['lag_case'] == 'nominal'})
        wc = [(dd, max(fl(r['Ms_long']) if r['stable'] == '1' else np.inf for r in rr if fl(r['delta']) == dd)) for dd in ds]
        un = [dd for dd, m in wc if not np.isfinite(m)]
        put(f'Lag{word(c)}Unstable', f'{1e3 * un[0]:.0f}' if un else f'$>${1e3 * ds[-1]:.0f}')   # stable over the whole grid: '>300'
        for (d0, m0), (d1, m1) in zip(wc, wc[1:]):
            if m0 < 2.0 <= m1:
                put(f'Lag{word(c)}MsTwo', 1e3 * (d0 + (d1 - d0) * ((2.0 - m0) / (m1 - m0) if np.isfinite(m1) else 0.0)), '{:.0f}')
                break
    # ESO z2 against the EKF feed-forward residual (eso_vs_ekf.csv, analysis/eso_ekf): per ADRC run, pooled over belt starts / speed changes
    ev = rd('eso_vs_ekf.csv')
    put('EsoRuns', str(len(ev)))
    for key, nm, fmt in (('best_lag_s', 'Lag', '{:.2f}'), ('corr_at_lag', 'CorrLag', '{:.2f}'), ('corr_z2_negres', 'CorrZero', '{:.2f}'), ('rms_ratio', 'RmsRatio', '{:.2f}')):
        v = [fl(r[key]) for r in ev]
        put(f'Eso{nm}Mean', np.mean(v), fmt); put(f'Eso{nm}Min', min(v), fmt); put(f'Eso{nm}Max', max(v), fmt)
    for key, nm in (('rms_z2', 'ZTwoRms'), ('rms_dvb', 'StepRms')):
        v = [1e3 * fl(r[key]) for r in ev]
        put(f'Eso{nm}Min', min(v), '{:.0f}'); put(f'Eso{nm}Max', max(v), '{:.0f}')
    # measurement error -> steering, |w_cmd / e_y| (meas_to_steer.csv, analysis/lateral): predicted fast / slow ratio, 0.3-1 and 1-3 Hz, design and identified plants
    ms = rd('meas_to_steer.csv')
    bk = [k for k in ms[0] if 'impact transient' in k or 'tilt / noise' in k]
    pl = [p for p in {r['plant'] for r in ms} if p.startswith(('design nominal', 'identified (k'))]
    g = lambda p, l, k: fl([r for r in ms if r['plant'] == p and r['law'] == l][0][k])
    rat = [g(p, f, k) / g(p, s_, k) for p in pl for k in bk for f in ('pid', 'smc') for s_ in ('adrc', 'pidslow')]
    put('SteerRatioMin', min(rat), '{:.0f}'); put('SteerRatioMax', max(rat), '{:.0f}'); put('SteerRatioMedian', float(np.median(rat)), '{:.0f}')
    pi = [p for p in pl if p.startswith('identified')][0]; pd_ = [p for p in pl if p.startswith('design nominal')][0]
    put('SteerRatioPidAdrcDesign', g(pd_, 'pid', bk[0]) / g(pd_, 'adrc', bk[0]), '{:.0f}'); put('SteerRatioPidAdrcIdent', g(pi, 'pid', bk[0]) / g(pi, 'adrc', bk[0]), '{:.0f}')
    pk = [k for k in ms[0] if k.startswith('pulse peak')][0]
    put('SteerPulseFast', g(pd_, 'pid', pk), '{:.3f}'); put('SteerPulseSlow', g(pd_, 'adrc', pk), '{:.4f}')
    # longitudinal Ms with the S1 actuator fit (ms_s1_floor.csv, treadmill_matlab design/timing); case a = case b (T below the 0.08 s MCU delay)
    for r in rd('ms_s1_floor.csv'):
        if r['case'] == 's1_floor':
            put('MsSOne' + word({'tuned PID': 'pid', 'SMC (PI equiv.)': 'smc', 'ADRC': 'adrc', 'baseline PID': 'pidbase'}[r['controller']]), fl(r['Ms_long']), '{:.2f}')
    # robustness table (robustness_table.csv, analysis/review_checks/robustness_table.m on the existing design and S1 models, 1.0 km/h):
    #   Design = worst case over the three design lag cases (nominal / steps / sysid_upper: max Ms, T, KS), SOne = S1 floor-step actuator fit.
    #   KS = noise at the x estimate (after the EKF) -> v_cmd, both loops closed [1/s], peak over w <= 2 pi 5 rad/s (5 Hz, lidar Nyquist)
    rb = rd('robustness_table.csv')
    for r_ctrl, c in (('tuned PID', 'pid'), ('SMC (PI equiv.)', 'smc'), ('ADRC', 'adrc'), ('baseline PID', 'pidbase')):
        for grp, gname in (('design', 'Design'), ('S1', 'SOne')):
            rr = [r for r in rb if r['controller'] == r_ctrl and r['group'] == grp]
            for key, nm, f_, agg in (('Ms', 'Ms', '{:.3f}', max), ('T_peak', 'TPeak', '{:.2f}', max), ('KS_peak_1_s', 'KsPeak', '{:.1f}', max)):
                put(f'Rob{nm}{gname}{word(c)}', agg(fl(r[key]) for r in rr), f_)
    # noise paths (noise_paths.csv, analysis/review_checks/noise_paths.m): peak gain <= 5 Hz of lidar x noise -> v_cmd [1/s] and wheel-speed noise -> v_cmd [-]
    #   through the linear EKF input, both loops closed; Design = worst case over the three lag cases, SOne = S1 fit
    npth = rd('noise_paths.csv')
    for r_ctrl, c in (('tuned PID', 'pid'), ('SMC (PI equiv.)', 'smc'), ('ADRC', 'adrc'), ('baseline PID', 'pidbase')):
        for grp, gname in (('design', 'Design'), ('S1', 'SOne')):
            rr = [r for r in npth if r['controller'] == r_ctrl and r['group'] == grp]
            put(f'NoiseLidar{gname}{word(c)}', max(fl(r['lidar_x_to_vcmd_peak_1_s']) for r in rr), '{:.1f}')
            put(f'NoiseWheel{gname}{word(c)}', max(fl(r['wheel_to_vcmd_peak']) for r in rr), '{:.2f}')
    # ---- review checks 18 Nov round c (analysis/review_checks_c; provenance in README)
    # drift steadiness (drift_extrapolation.csv: first-order extrapolation with the closed-loop tau; pairs: differences with 95 % intervals)
    de = rd('drift_extrapolation.csv')
    for g in 'ABCD':
        rr = [r for r in de if r['run'].startswith(g + '_')]
        put(f'DriftWin{g}', np.mean([fl(r['mean_mm']) for r in rr]), '{:.1f}'); put(f'DriftYinf{g}', np.mean([fl(r['yinf_taulong']) for r in rr]), '{:.1f}')
        put(f'DriftTau{g}', np.mean([fl(r['tau_long']) for r in rr]), '{:.0f}'); put(f'DriftSlopeMax{g}', max(abs(fl(r['slope_mm_min'])) for r in rr), '{:.1f}')
    for r in rd('drift_extrapolation_pairs.csv'):
        put(f"DriftDiff{r['a']}{r['b']}", fl(r['extrapolated_diff_mm']), '{:.1f}'); put(f"DriftDiffWin{r['a']}{r['b']}", fl(r['window_mean_diff_mm']), '{:.1f}'); put(f"DriftDiffZ{r['a']}{r['b']}", fl(r['z_autocorr']), '{:.1f}')
    # yaw offset vs reference (yaw_hold_by_run.csv, yaw_dy_drift.csv, yaw_pre_impact_box.csv, reference_rotation.csv)
    rot = rd('reference_rotation.csv'); put('RefRotIcp', fl(rot[0]['rotation_deg_18nov_onto_11nov']), '{:.2f}')
    yh = rd('yaw_hold_by_run.csv'); dd = rd('yaw_dy_drift.csv'); pb = rd('yaw_pre_impact_box.csv')
    sel = lambda f: [fl(r['yaw_mean_deg']) for r in yh if f(r)]
    put('HoldYawSTwoMean', np.mean(sel(lambda r: r['date'] == '2026-11-13' and r['controller'] in ('pid', 'smc', 'adrc') and r['console_kmh'] in ('1.0', '1.5'))), '{:+.2f}')
    put('HoldYawDriftMean', np.mean([fl(r['yaw_deg']) for r in dd]), '{:+.2f}'); put('HoldYawDriftMin', min(fl(r['yaw_deg']) for r in dd), '{:+.2f}'); put('HoldYawDriftMax', max(fl(r['yaw_deg']) for r in dd), '{:+.2f}')
    put('DyDriftMean', np.mean([fl(r['dy_fit_mms']) for r in dd]), '{:.2f}'); put('DySlopeMax', max(abs(fl(r['y_slope_mms'])) for r in dd), '{:.2f}')
    b18 = [fl(r['yaw_pre']) for r in pb if r['date'] == '2026-11-18']; put('HoldYawBoxEighteenMin', min(b18), '{:+.2f}'); put('HoldYawBoxEighteenMax', max(b18), '{:+.2f}')
    put('HoldYawPredEighteen', np.mean(sel(lambda r: r['date'] == '2026-11-13' and r['controller'] in ('pid', 'smc', 'adrc') and r['console_kmh'] in ('1.0', '1.5'))) - fl(rot[0]['rotation_deg_18nov_onto_11nov']), '{:+.2f}')
    # timing budget (timing_budget.csv)
    tb = {r['component']: fl(r['ms']) for r in rd('timing_budget.csv')}
    for key, nm, f_ in (('lidar_pose age (receive - stamp)', 'TimingAge', '{:.0f}'), ('registration reference time: mid sweep (mean point time, no deskew)', 'TimingMidSweep', '{:.0f}'),
                        ('SUM, mid-sweep reference (stamp = firing assumed; <= 5 ms lower otherwise)', 'TimingSumMid', '{:.0f}'), ('SUM, end-of-sweep reference (if the pose were end-referenced)', 'TimingSumEnd', '{:.0f}'),
                        ('gap: compensated - mid-sweep sum', 'TimingGapComp', '{:.0f}'), ('gap: refit - mid-sweep sum', 'TimingGapRefit', '{:.0f}'),
                        ('  of which localizer wall time (latency_ms median)', 'TimingLocalizer', '{:.0f}'), ('EKF: pose is applied at stamp + 190, i.e. waits for the wheel state', 'TimingPendingWait', '{:.0f}')):
        put(nm, tb[key], f_)
    # lateral design model (lateral_design_ms.csv: full model, worst case sysid upper unless stated)
    ld = rd('lateral_design_ms.csv')
    def lm(design, case='sysid_upper'):
        v = [fl(r['lat_Ms']) for r in ld if r['design'] == design and r['lag_case'] == case]; assert v, design; return v[0]
    put('LatMsAdrc', lm('ADRC wc 0.2262 wo 1.131'), '{:.3f}'); put('LatMsPidRef', lm('PID wn 1 zeta 0.8'), '{:.3f}')
    put('LatMsAdrcEsoOff', lm('ADRC wo 0.001 (ESO effectively off)'), '{:.3f}'); put('LatMsAdrcIdealEst', lm('ADRC ablation: ideal state (no EKF, no lidar)'), '{:.3f}')
    put('LatMsAdrcNoLag', lm('ADRC ablation: yaw actuator lag 1 ms (was 125)'), '{:.3f}'); put('LatMsAdrcNoLagNoDelay', lm('ADRC ablation: lag 1 ms and physical dead time 0'), '{:.3f}')
    put('LatMsAdrcNoLidarDelay', lm('ADRC ablation: lidar latency 2 ms (was 42)'), '{:.3f}'); put('LatMsAdrcFloor', lm('ADRC ablation: ideal state, lag 1 ms, no delay (T 0)'), '{:.3f}')
    put('LatMsAdrcWoHalf', lm('ADRC wc 0.2262 wo 0.500'), '{:.3f}'); put('LatMsAdrcWoThree', lm('ADRC wc 0.2262 wo 3.000'), '{:.3f}')
    for z, zn in ((1.0, 'One'), (0.8, 'ZeroEight')):
        for ki, kn in ((0.0, 'NoKi'), (0.01, 'KiZeroZeroOne')):
            v = max(fl(r['lat_Ms']) for r in ld if r['design'] == f'PID-slow wn 0.2262 zeta {z:.1f} ki_y {ki:.3f}'); put(f'LatMsPidSlow{zn}{kn}', v, '{:.3f}')
    # box per-run table (box_runs_s2_18nov.csv)
    bx = rd('box_runs_s2_18nov.csv'); b18 = [r for r in bx if r['session'] == '18 Nov']; b2 = [r for r in bx if r['session'] == 'S2']
    put('BoxPreYEighteenMin', min(fl(r['y_pre_mm_first']) for r in b18), '{:+.1f}'); put('BoxPreYEighteenMax', max(fl(r['y_pre_mm_first']) for r in b18), '{:+.1f}')
    put('BoxPreYSTwoMin', min(fl(r['y_pre_mm_first']) for r in b2), '{:+.1f}'); put('BoxPreYSTwoMax', max(fl(r['y_pre_mm_first']) for r in b2), '{:+.1f}')
    put('BoxLatPNinetyFiveEighteenMin', min(fl(r['lat_p95_run_ms']) for r in b18), '{:.0f}'); put('BoxLatPNinetyFiveEighteenMax', max(fl(r['lat_p95_run_ms']) for r in b18), '{:.0f}')
    put('BoxLatPNinetyFiveSTwoMin', min(fl(r['lat_p95_run_ms']) for r in b2), '{:.0f}'); put('BoxLatPNinetyFiveSTwoMax', max(fl(r['lat_p95_run_ms']) for r in b2), '{:.0f}')
    # run inventory (hardware_runs.csv)
    hw = rd('hardware_runs.csv'); put('InvBags', len(hw), '{:.0f}')
    for ses, nm in (('S1', 'SOne'), ('S2', 'STwo'), ('18 Nov', 'Eighteen')): put(f'InvBags{nm}', sum(1 for r in hw if r['session'] == ses), '{:.0f}')
    put('InvBagsUsedP', sum(1 for r in hw if 'P' in r['analyses'].split()), '{:.0f}'); put('InvBagsExcluded', sum(1 for r in hw if r['excluded_because']), '{:.0f}')
    with open(os.path.join(ROOT, 'tex', 'numbers.tex'), 'w') as f:
        f.write('% generated by paper/scripts/make_numbers.py from paper/data/*.csv -- do not edit by hand\n')
        for k in sorted(N):
            f.write(f'\\newcommand{{\\{k}}}{{{N[k]}}}\n')
    print(f'{len(N)} macros -> tex/numbers.tex')


if __name__ == '__main__':
    main()
