#!/usr/bin/env python3
"""tex/numbers.tex from paper/data/*.csv: every number in the text comes from here (\\newcommand macros; no hand-copied numbers).

    python3 paper/scripts/make_numbers.py
"""
import csv
import glob
import json
import os
import re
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
    put('SmcFourAge', fl(sm4['pose_age_med_ms']), '{:.0f}'); assert max((r for r in rd('bs_cut.csv') if r['controller'] == 'smc' and np.isfinite(fl(r['bs_x_peak_cut_mm']))), key=lambda r: abs(fl(r['bs_x_peak_cut_mm'])))['label'] == 'box25_smc_r4'   # text: the largest SMC belt-start peak
    put('SmcFourBeltStart', fl({r['label']: r for r in rd('bs_cut.csv')}['box25_smc_r4']['bs_x_peak_cut_mm']), '{:.0f}')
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
    put('HwCmdRatio', hw / hwb, '{:.2f}')                     # hardware: tuned / baseline PID command noise, same window (design limit CmdStdFactor)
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
            if m0 < LAG_MS_LIMIT <= m1:
                put(f'Lag{word(c)}MsTwo', 1e3 * (d0 + (d1 - d0) * ((LAG_MS_LIMIT - m0) / (m1 - m0) if np.isfinite(m1) else 0.0)), '{:.0f}')
                break
    setup_and_method(runs, hits)
    from appendix_numbers import appendix_numbers
    appendix_numbers(put)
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
    # residual left by the EKF feed-forward relative to the belt-speed change, per ADRC run (eso_vs_ekf.csv)
    rp = [100 * fl(r['rms_res']) / fl(r['rms_dvb']) for r in ev]
    put('EsoResPctLo', min(rp), '{:.0f}'); put('EsoResPctHi', max(rp), '{:.0f}'); put('EsoResPctMean', np.mean(rp), '{:.0f}')
    # predicted fast / slow steering: mean of PID and SMC over mean of ADRC and PID-slow, per plant and band (meas_to_steer.csv)
    gr = [(g(p, 'pid', k) + g(p, 'smc', k)) / (g(p, 'adrc', k) + g(p, 'pidslow', k)) for p in pl for k in bk]
    put('SteerRatioGroupLo', min(gr), '{:.0f}'); put('SteerRatioGroupHi', max(gr), '{:.0f}')
    # open-loop floor yaw-rate steps of 26 Oct (yaw_openloop.csv, scripts/yaw_openloop.py)
    yo = rd('yaw_openloop.csv')[0]
    put('YawOlK', fl(yo['k']), '{:.2f}'); put('YawOlT', fl(yo['T']), '{:.2f}'); put('YawOlTau', fl(yo['tau']), '{:.2f}')
    put('YawOlLag', fl(yo['T']) + fl(yo['tau']), '{:.2f}'); put('YawOlRtwo', fl(yo['r2']), '{:.2f}')
    am = [float(x) for x in yo['amps_rad_s'].split()]
    put('YawOlAmpLo', min(am), '{:.1f}'); put('YawOlAmpHi', max(am), '{:.1f}'); put('YawOlNSteps', yo['n_steps'])
    put('YawOlStepGainLo', fl(yo['gain_step_min']), '{:.2f}'); put('YawOlStepGainHi', fl(yo['gain_step_max']), '{:.2f}')
    # lag the lateral barrier assumes: dead time + first-order lag (Appendix D)
    put('LatBarLagS', float(N['LatBarDead']) + float(N['LatBarTau']), '{:.2f}')
    # robustness table (robustness_table.csv, analysis/review_checks/robustness_table.m on the existing design and S1 models, 1.0 km/h):
    #   Design = worst case over the three design lag cases (nominal / steps / sysid_upper: max Ms, T, KS), SOne = S1 floor-step actuator fit.
    #   KS = noise at the x estimate (after the EKF) -> v_cmd, both loops closed [1/s], peak over w <= 2 pi 5 rad/s (5 Hz, lidar Nyquist)
    rb = rd('robustness_table.csv')
    for r_ctrl, c in (('tuned PID', 'pid'), ('SMC (PI equiv.)', 'smc'), ('ADRC', 'adrc'), ('baseline PID', 'pidbase')):
        for grp, gname in (('design', 'Design'), ('S1', 'SOne')):
            rr = [r for r in rb if r['controller'] == r_ctrl and r['group'] == grp]
            for key, nm, f_, agg in (('Ms', 'Ms', '{:.3f}', max), ('T_peak', 'TPeak', '{:.2f}', max), ('KS_peak_1_s', 'KsPeak', '{:.2f}', max)):
                put(f'Rob{nm}{gname}{word(c)}', agg(fl(r[key]) for r in rr), f_)
    ks = lambda c: max(fl(r['KS_peak_1_s']) for r in rb if r['controller'] == c and r['group'] == 'design')
    put('RobKsRatioPidAdrc', ks('tuned PID') / ks('ADRC'), '{:.1f}')     # noise sensitivity at a common Ms: PID over ADRC (design worst case)
    put('RobKsFmaxHz', '5')                                             # band of the KS peak: lidar Nyquist (robustness_table.m)
    # lidar effective lag refitted on the belt runs (refit_lidar_offset_windows.csv, analysis/review_checks/refit_lidar_offset.py):
    #   20 s sliding windows, step 5 s, cross-correlation of d/dt lidar x with the wheel speed; kept: correlation >= 0.5 and offset > 0.1 s
    #   (the search edge), runs with >= 5 kept windows. The 28 Oct run G2 is the run that gave \LidarTimeOffsetS and is reported as a check.
    ro = [r for r in rd('refit_lidar_offset_windows.csv') if fl(r['corr']) >= 0.5 and fl(r['offset_s']) > 0.1]
    rb_ = {b: [fl(r['offset_s']) for r in ro if r['bag'] == b] for b in dict.fromkeys(r['bag'] for r in ro)}
    rb_ = {b: v for b, v in rb_.items() if len(v) >= 5}
    gtwo = [b for b in rb_ if b.startswith('run_20261028')]
    assert len(gtwo) == 1, gtwo
    put('RefitGtwoMedian', np.median(rb_[gtwo[0]]), '{:.3f}')
    meds = [np.median(v) for b, v in rb_.items() if b not in gtwo]
    wins = [x for b, v in rb_.items() if b not in gtwo for x in v]
    put('RefitNRuns', str(len(meds))); put('RefitNWindows', str(len(wins)))
    put('RefitOffsetMean', np.mean(meds), '{:.2f}'); put('RefitOffsetSd', np.std(meds, ddof=1), '{:.3f}')
    put('RefitOffsetLo', min(meds), '{:.3f}'); put('RefitOffsetHi', max(meds), '{:.3f}')
    put('RefitDiffMs', 1e3 * (np.mean(meds) - float(N['LidarTimeOffsetS'])), '{:.0f}')
    # design Ms if the true lidar stamp error were 0.05 s (ms_stamp_error.csv, analysis/review_checks/ms_stamp_error.m; worst case over the lag cases)
    ms_ = lambda v: [max(fl(r['Ms']) for r in rd('ms_stamp_error.csv') if r['variant'] == v and r['controller'] == c)
                     for c in ('tuned PID', 'SMC (PI equiv.)', 'ADRC', 'baseline PID')]
    put('MsStampKeptLo', min(ms_('a')), '{:.1f}'); put('MsStampKeptHi', max(ms_('a')), '{:.0f}')   # (a) EKF keeps 0.19 s, true error 0.05 s
    put('StampErrAltS', fl([r for r in rd('ms_stamp_error.csv') if r['variant'] == 'a'][0]['stamp_error_s']), '{:.2f}')
    put('MsStampConsHi', max(ms_('b')), '{:.2f}')                                                  # (b) model and EKF both 0.05 s
    # noise paths (noise_paths.csv, analysis/review_checks/noise_paths.m): peak gain <= 5 Hz of lidar x noise -> v_cmd [1/s] and wheel-speed noise -> v_cmd [-]
    #   through the linear EKF input, both loops closed; Design = worst case over the three lag cases, SOne = S1 fit
    npth = rd('noise_paths.csv')
    for r_ctrl, c in (('tuned PID', 'pid'), ('SMC (PI equiv.)', 'smc'), ('ADRC', 'adrc'), ('baseline PID', 'pidbase')):
        for grp, gname in (('design', 'Design'), ('S1', 'SOne')):
            rr = [r for r in npth if r['controller'] == r_ctrl and r['group'] == grp]
            put(f'NoiseLidar{gname}{word(c)}', max(fl(r['lidar_x_to_vcmd_peak_1_s']) for r in rr), '{:.1f}')
            put(f'NoiseWheel{gname}{word(c)}', max(fl(r['wheel_to_vcmd_peak']) for r in rr), '{:.2f}')
    lab_20261118()
    with open(os.path.join(ROOT, 'tex', 'numbers.tex'), 'w') as f:
        f.write('% generated by paper/scripts/make_numbers.py from paper/data/*.csv -- do not edit by hand\n')
        for k in sorted(N):
            v = re.sub(r'(?<![\w.}-])-(?=\d)', r'\\ensuremath{-}', N[k])     # a leading minus as a typographic minus (text and math mode)
            f.write(f'\\newcommand{{\\{k}}}{{{v}}}\n')
    print(f'{len(N)} macros -> tex/numbers.tex')


def lab_20261118():
    """Lab of 18 Nov (belt speed, lateral drift, open-loop yaw on the belt, box faults, static camera check) and the
    second review round (D term, equal noise budget, dead-time fits). Sources: paper/scripts/import_lab_20261118.py."""
    # --- belt speed: tape loop / revolution time against the console set point (belt_speed.csv) ---------------------
    bs = rd('belt_speed.csv')
    put('BeltLoopM', fl(bs[0]['loop_m']), '{:.2f}')
    put('BeltRevN', str(sum(int(r['n_rev']) for r in bs)))
    for r in bs:
        tag = {'1.0': 'One', '1.5': 'Fifteen', '2.0': 'Twenty'}[r['console_kmh']]
        true_mps = fl(r['loop_m']) / fl(r['rev_time_s'])
        put('BeltTrue' + tag + 'Mps', true_mps, '{:.3f}')
        put('BeltTrue' + tag + 'Kmh', 3.6 * true_mps, '{:.2f}')
        put('BeltTrueOverSet' + tag, true_mps / (fl(r['console_kmh']) / 3.6), '{:.3f}')
        if r['ekf_mps']:
            put('BeltEkfOverTrue' + tag, fl(r['ekf_mps']) / true_mps, '{:.3f}')
    hi = [fl(r['ekf_mps']) / (fl(r['loop_m']) / fl(r['rev_time_s'])) for r in bs if r['ekf_mps']]
    put('BeltEkfHighLoPct', 100 * (min(hi) - 1), '{:.0f}'); put('BeltEkfHighHiPct', 100 * (max(hi) - 1), '{:.0f}')
    # --- lateral drift test A-D (drift_runs.csv, analysis/lab_20261118/drift.py) ------------------------------------
    dr = rd('drift_runs.csv')
    cond = {'A': 'PidSlow', 'B': 'PidKi', 'C': 'Adrc', 'D': 'AdrcNoEso'}
    for c, nm in cond.items():
        rr = [r for r in dr if r['cond'] == c]
        put('Drift' + nm + 'N', str(len(rr)))
        put('Drift' + nm + 'Mean', np.mean([fl(r['ekf_mean_mm']) for r in rr]), '{:.1f}')
        cam = [fl(r['cam_mean_mm']) for r in rr if r['cam_mean_mm']]
        put('Drift' + nm + 'Cam', np.mean(cam), '{:.1f}')
        put('Drift' + nm + 'Pred', np.mean([fl(r['pred_y_ss_mm']) for r in rr]), '{:.1f}')
    put('DriftNRuns', str(len(dr)))
    put('DriftWinLo', min(fl(r['window_s']) for r in dr), '{:.0f}')
    put('DriftWinHi', max(fl(r['window_s']) for r in dr), '{:.0f}')
    put('DriftDyLo', min(fl(r['dy_mm_s']) for r in dr), '{:.2f}')
    put('DriftDyHi', max(fl(r['dy_mm_s']) for r in dr), '{:.2f}')
    put('DriftDpsiLo', min(abs(fl(r['dpsi_mrad_s'])) for r in dr), '{:.2f}')
    put('DriftDpsiHi', max(abs(fl(r['dpsi_mrad_s'])) for r in dr), '{:.2f}')
    put('DriftYawLo', min(fl(r['yaw_deg']) for r in dr), '{:.2f}')
    put('DriftYawHi', max(fl(r['yaw_deg']) for r in dr), '{:.2f}')
    eso = [abs(fl(r['dpsi_eso_mrad_s'])) for r in dr if r['dpsi_eso_mrad_s']]
    put('DriftEsoLo', min(eso), '{:.2f}'); put('DriftEsoHi', max(eso), '{:.2f}')
    # prediction with the drift parameters of condition A only (Section 4.3): PID law y_ss = vb dpsi / wn^2 + 2 zeta dy / wn,
    # ADRC law y_ss = 2 dy / wc_y (the ESO cancels dpsi), PID with integral y_ss = 0
    a = [r for r in dr if r['cond'] == 'A']
    dy_a = np.mean([fl(r['dy_mm_s']) for r in a]); dps_a = np.mean([fl(r['dpsi_mrad_s']) for r in a])
    vb_a = np.mean([fl(r['vb_mps']) for r in a]); wn = float(N['PidSlowWn']); zt = float(N['PidSlowZeta'])
    pred = {'A': 1e3 * vb_a * 1e-3 * dps_a / wn ** 2 + 2 * zt * dy_a / wn}
    pred['D'] = pred['A']
    pred['C'] = 2 * dy_a / float(N['AdrcWcY'])
    pred['B'] = 0.0
    put('DriftPredTermPsi', 1e3 * vb_a * 1e-3 * dps_a / wn ** 2, '{:.1f}')
    put('DriftPredTermY', 2 * zt * dy_a / wn, '{:.1f}')
    for c, nm in cond.items():
        put('Drift' + nm + 'Pred', pred[c], '{:.1f}')
    put('DriftPredErrMax', max(abs(pred[r['cond']] - fl(r['ekf_mean_mm'])) for r in dr), '{:.1f}')
    put('DriftPredErrMean', max(abs(pred[c] - np.mean([fl(r['ekf_mean_mm']) for r in dr if r['cond'] == c]))
                                for c in cond), '{:.1f}')
    put('DriftEsoCost', (np.mean([fl(r['ekf_mean_mm']) for r in dr if r['cond'] == 'C'])
                         - np.mean([fl(r['ekf_mean_mm']) for r in dr if r['cond'] == 'D'])), '{:.1f}')
    put('DriftSdLo', min(fl(r['ekf_sd_mm']) for r in dr), '{:.1f}')
    put('DriftSdHi', max(fl(r['ekf_sd_mm']) for r in dr), '{:.1f}')
    put('DriftCamSdLo', min(fl(r['cam_sd_mm']) for r in dr if r['cam_sd_mm']), '{:.1f}')
    put('DriftCamSdHi', max(fl(r['cam_sd_mm']) for r in dr if r['cam_sd_mm']), '{:.1f}')
    put('DriftLineLo', min(fl(r['line_hz']) for r in dr), '{:.2f}')
    put('DriftLineHi', max(fl(r['line_hz']) for r in dr), '{:.2f}')
    put('DriftCamShare', np.mean([fl(r['cam_sd_mm']) for r in dr if r['cam_sd_mm']])
        / np.mean([fl(r['ekf_sd_mm']) for r in dr if r['cam_sd_mm']]), '{:.2f}')
    put('DriftCamOffsetMax', max(abs(fl(r['cam_mean_mm']) - fl(r['ekf_mean_mm'])) for r in dr if r['cam_mean_mm']), '{:.1f}')
    put('DriftTrendMax', max(abs(fl(r['trend_mm_min'])) for r in dr), '{:.0f}')
    put('DriftKiY', '0.01')                                                     # pid.ki_y of condition B (control.yaml)
    # --- open-loop yaw steps on the belt (yaw_ol_belt.csv, analysis/lab_20261118/ol_fit.py) -------------------------
    yo = rd('yaw_ol_belt.csv')
    put('YawBeltNSteps', str(len(yo)))
    amps = sorted({abs(fl(r['w'])) for r in yo})
    for a, nm in zip(amps, ('Lo', 'Hi')):
        put('YawBeltAmp' + nm, a, '{:.2f}')
        put('YawBeltGain' + nm, np.mean([fl(r['gk']) for r in yo if abs(fl(r['w'])) == a]), '{:.2f}')
    put('YawBeltGainMin', min(fl(r['gk']) for r in yo), '{:.2f}')
    put('YawBeltGainMax', max(fl(r['gk']) for r in yo), '{:.2f}')
    asym = [abs(fl(p['gk']) - fl(n['gk'])) / max(fl(p['gk']), fl(n['gk']))
            for a in amps for p in yo if fl(p['w']) == a for n in yo if fl(n['w']) == -a]
    put('YawBeltAsymPct', 100 * max(asym), '{:.0f}')
    put('YawBeltLagMax', max(fl(r['gT']) + fl(r['gtau']) for r in yo), '{:.2f}')
    put('YawBeltRtwoLo', min(fl(r['gr2']) for r in yo), '{:.2f}')
    # --- box runs of 18 Nov added to the fault counts (box_events_1118.csv + box_hits.csv) -------------------------
    be = rd('box_events_1118.csv')
    new = [r for r in be if r['run'].endswith('_r1') and ('pidslow08' in r['run'] or 'pidslow10' in r['run'])
           or r['run'] == 'box25_adrc_r5']
    old = rd('box_hits.csv')
    runs_old = {g: {r['run'] for r in old if r['group'] == g} for g in ('fast', 'slow')}
    flt_old = {g: {r['run'] for r in old if r['group'] == g and int(r['fault_d'])} for g in ('fast', 'slow')}
    hits_old = {g: sum(1 for r in old if r['group'] == g) for g in ('fast', 'slow')}
    fhits_old = {g: sum(int(r['fault_d']) for r in old if r['group'] == g) for g in ('fast', 'slow')}
    nf, nr = len(new), len(new)                                                  # one impact per run, all faulted
    sr, sf = len(runs_old['slow']) + nr, len(flt_old['slow']) + nf
    sh, sfh = hits_old['slow'] + nr, fhits_old['slow'] + nf
    fr, ff = len(runs_old['fast']), len(flt_old['fast'])
    fh, ffh = hits_old['fast'], fhits_old['fast']
    put('BoxNewRuns', str(nr))
    put('BoxAllFaultRunsSlow', f'{sf}/{sr}'); put('BoxAllFaultRunsFast', f'{ff}/{fr}')
    put('BoxAllFaultHitsSlow', f'{sfh}/{sh}'); put('BoxAllFaultHitsFast', f'{ffh}/{fh}')
    put('BoxAllFaultRunP', fisher(ff, fr, sf, sr), '{:.2f}')
    put('BoxAllFaultHitP', fisher(ffh, fh, sfh, sh), '{:.2f}')
    put('BoxAllFaultRunsSlowPlus', f'{sf + 1}/{sr + 1}')                         # with the ADRC run that was not recorded
    put('BoxAllFaultRunPPlus', fisher(ff, fr, sf + 1, sr + 1), '{:.2f}')
    put('BoxAllFaultHitsSlowPlus', f'{sfh + 1}/{sh + 1}')
    put('BoxAllFaultHitPPlus', fisher(ffh, fh, sfh + 1, sh + 1), '{:.2f}')
    slow_old = [r for r in be if r not in new and ('pidslow' in r['run'] or 'adrc' in r['run'])]
    put('BoxPreNewLo', min(fl(r['y_base']) for r in new), '{:.1f}')
    put('BoxPreNewHi', max(fl(r['y_base']) for r in new), '{:.1f}')
    put('BoxPreOldLo', min(fl(r['y_base']) for r in slow_old), '{:.1f}')
    put('BoxPreOldHi', max(fl(r['y_base']) for r in slow_old), '{:.1f}')
    put('BoxReboundNewLo', min(fl(r['dy_max']) for r in new), '{:.0f}')
    put('BoxReboundNewHi', max(fl(r['dy_max']) for r in new), '{:.0f}')
    put('BoxReboundOldLo', min(fl(r['dy_max']) for r in slow_old), '{:.0f}')
    put('BoxReboundOldHi', max(fl(r['dy_max']) for r in slow_old), '{:.0f}')
    put('BoxYEstopMm', '30')                                                     # |y| at which today's runs faulted (margins.y_estop)
    put('BoxPeakNewHi', max(fl(r['y_max']) for r in new), '{:.0f}')              # the excursion reached, pre-impact offset included
    marg = [30 - max(abs(fl(r['y_min'])), abs(fl(r['y_max']))) for r in slow_old]
    put('BoxOldMarginLo', min(marg), '{:.0f}'); put('BoxOldMarginHi', sorted(marg)[1], '{:.0f}')
    # --- static camera check (cam_static_fit.csv, cam_static_cal.csv) ----------------------------------------------
    cf = rd('cam_static_fit.csv')[0]
    put('CamStaticN', cf['n_plateaus'])
    put('CamStaticRmsLo', fl(cf['affine_rms_mm']), '{:.2f}'); put('CamStaticRmsHi', fl(cf['sim_rms_mm']), '{:.1f}')
    put('CamLongScalePct', 100 * (fl(cf['cam_per_lidar_x']) - 1), '{:.0f}')
    put('CamSimScalePct', 100 * (1 / fl(cf['sim_scale']) - 1), '{:.0f}')
    put('CamTagHeightMm', cf['tag_height_mm']); put('CamMmPerDeg', fl(cf['mm_per_deg_roll']), '{:.2f}')
    tilt = np.degrees(np.arctan(float(N['BoxHeightMm']) / float(N['TrackWidthMm'])))
    put('CamRollMaxDeg', tilt, '{:.1f}'); put('CamRollMaxMm', fl(cf['mm_per_deg_roll']) * tilt, '{:.0f}')
    # --- D term and equal noise budget (dterm_check.csv, realistic_pareto.csv) -------------------------------------
    dt = {r['variant']: r for r in rd('dterm_check.csv')}
    put('DtermPidPeak', fl(dt['tuned PID']['peak_design_mm']), '{:.1f}')
    put('DtermPiPeak', fl(dt['best PI at the bound']['peak_design_mm']), '{:.1f}')
    put('DtermNoDMs', fl(dt['tuned PID, no D']['Ms']), '{:.2f}')
    put('DtermNoDPeak', fl(dt['tuned PID, no D']['peak_real_mm']), '{:.1f}')
    rp = rd('realistic_pareto.csv')
    ch = {r['controller']: r for r in rp if r['chosen'] == '1'}
    base = [r for r in rp if r['controller'] == 'ROBOT'][0]                      # the baseline PID as it runs on the robot
    for c, nm in (('PID', 'Pid'), ('PI', 'Pi'), ('SMC', 'Smc'), ('ADRC', 'Adrc')):
        put('EqBudget' + nm + 'Peak', fl(ch[c]['peak_real_mm']), '{:.1f}')
        put('EqBudget' + nm + 'Std', fl(ch[c]['std_real_mms']), '{:.2f}')
    put('EqBudgetBasePeak', fl(base['peak_real_mm']), '{:.1f}')
    put('EqBudgetBaseStd', fl(base['std_real_mms']), '{:.2f}')
    put('EqBudgetPidOverBase', fl(ch['PID']['std_real_mms']) / fl(base['std_real_mms']), '{:.2f}')
    put('EqBudgetFactor', '1.5')                                                 # budget asked for: 1.5 x the baseline's hardware command noise
    cap = fl(ch['PID']['std_real_mms']) * 1.5 / float(N['HwCmdRatio'])           # the same ratio as on hardware, scaled to 1.5
    put('EqBudgetCapStd', cap, '{:.1f}')
    front = min(((fl(r['std_real_mms']), fl(r['peak_real_mm'])) for r in rp
                 if r['controller'] == 'PID' and fl(r['std_real_mms']) <= cap), key=lambda t: t[1])
    put('EqBudgetCapPeak', front[1], '{:.0f}'); put('EqBudgetCapPeakStd', front[0], '{:.1f}')
    others = [fl(ch['PI']['peak_real_mm']), fl(ch['SMC']['peak_real_mm']), fl(base['peak_real_mm'])]
    put('EqBudgetOthersLo', min(others), '{:.0f}'); put('EqBudgetOthersHi', max(others), '{:.0f}')
    put('EqBudgetGapFull', min(others) - fl(ch['PID']['peak_real_mm']), '{:.0f}')
    put('EqBudgetGapCap', min(others) - front[1], '{:.0f}')
    # --- fitted actuator dead time against the model's assumption (delay_fits.csv) ---------------------------------
    df = {r['case']: r for r in rd('delay_fits.csv')}
    put('DelayBeltT', fl(df['belt, comparison runs']['T_v_s']), '{:.2f}')
    put('DelaySOneT', fl(df['S1 floor']['T_v_s']), '{:.3f}')
    put('DelaySOneXcorrT', fl(df['S1 floor, cross-correlation']['T_v_s']), '{:.3f}')
    put('DelaySOnePessLoMs', 1e3 * (fl(df['S1 floor, cross-correlation']['model_cmd_to_meas_s'])
                                    - fl(df['S1 floor, cross-correlation']['T_v_s'])), '{:.0f}')
    put('DelaySOnePessHiMs', 1e3 * (fl(df['S1 floor']['model_cmd_to_meas_s']) - fl(df['S1 floor']['T_v_s'])), '{:.0f}')


# ---------------------------------------------------------------------------------------------------------------------------------------------------
# Setup, configuration and method constants (paper text, captions, appendices). Every value is read from the file named in its comment; the few that
# exist only in the lab notes are constants here, with the note as the source.
# ---------------------------------------------------------------------------------------------------------------------------------------------------
WS = os.path.dirname(ROOT)
SRC = os.path.join(WS, 'src', 'treadmill')
MATLAB = os.path.expanduser('~/treadmill_matlab')
GT = os.path.expanduser('~/erdem_jackal_data/ground_truth')
LAG_MS_LIMIT = 2.0          # Ms level at which the Lag*MsTwo delays are read (main(): lag sensitivity)


def ros_params(path, node):
    import yaml
    return yaml.safe_load(open(path))[node]['ros__parameters']


def const(path, name):
    """Value of a module-level constant `NAME = value` (or `A, NAME = a, value`) in a Python source file, without importing it."""
    import ast
    for node in ast.parse(open(path).read()).body:
        if isinstance(node, ast.Assign):
            for tgt in node.targets:
                names = [tgt] if isinstance(tgt, ast.Name) else (tgt.elts if isinstance(tgt, ast.Tuple) else [])
                for i, n in enumerate(names):
                    if isinstance(n, ast.Name) and n.id == name:
                        v = ast.literal_eval(node.value)
                        return v[i] if isinstance(tgt, ast.Tuple) else v
    raise KeyError(f'{name} not in {path}')


def argparse_default(path, flag):
    import re
    m = re.search(re.escape(flag) + r"'[^)]*default=([0-9.]+)", open(path).read())
    return float(m.group(1))


def md_table_rows(path, first_cell_prefix):
    """Rows of a generated markdown table whose first cell starts with first_cell_prefix (cells stripped)."""
    out = []
    for line in open(path):
        if line.startswith('| ' + first_cell_prefix):
            out.append([c.strip() for c in line.strip().strip('|').split('|')])
    return out


def setup_and_method(runs, hits):
    ctl = os.path.join(SRC, 'erdem_treadmill_control', 'config')
    cn = ros_params(os.path.join(ctl, 'control.yaml'), 'controller_node')                      # defaults (SMC / ADRC law gains, rate)
    cs = ros_params(os.path.join(ctl, 'control.yaml'), 'safety_supervisor')
    rn = ros_params(os.path.join(ctl, 'control_robot.yaml'), 'controller_node')                # robot overrides (feed-forward filter)
    rs = ros_params(os.path.join(ctl, 'control_robot.yaml'), 'safety_supervisor')
    tn = ros_params(os.path.join(ctl, 'profiles', 'tuned.yaml'), 'controller_node')            # profile 'tuned' (the hardware runs)
    ts = ros_params(os.path.join(ctl, 'profiles', 'tuned.yaml'), 'safety_supervisor')
    est = os.path.join(SRC, 'erdem_treadmill_estimator', 'config')
    en = ros_params(os.path.join(est, 'estimator.yaml'), 'treadmill_ekf')
    er = ros_params(os.path.join(est, 'estimator_robot.yaml'), 'treadmill_ekf')
    import yaml
    tm = yaml.safe_load(open(os.path.join(SRC, 'erdem_treadmill_description', 'config', 'treadmill.yaml')))['treadmill']
    ps = os.path.join(SRC, 'erdem_treadmill_tools', 'erdem_treadmill_tools', 'protocol_steps.py')
    pmx = os.path.join(SRC, 'erdem_treadmill_tools', 'erdem_treadmill_tools', 'protocol_metrics.py')
    bh = os.path.join(WS, 'analysis', 'disturbance', 'box_hits_20261113.py')
    # treadmill and robot: treadmill.yaml (belt measured 28 Oct), control.yaml supervisor geometry (Jackal J100 with fenders)
    put('BeltLengthM', tm['belt']['length']['value'], '{:.2f}'); put('BeltWidthM', tm['belt']['width']['value'], '{:.2f}')
    put('RobotLengthM', cs['geometry']['robot_length'], '{:.3f}'); put('RobotWidthM', cs['geometry']['robot_width'], '{:.2f}')
    # protocol: protocol_steps.py (console setting of the protocol runs = the first entry of SPEEDS_KMH; step sizes; belt-start detection)
    put('ProtoSetKmh', const(ps, 'SPEEDS_KMH')[0]); put('StepXMm', 1e3 * const(ps, 'STEP_X'), '{:.0f}'); put('StepYMm', 1e3 * const(ps, 'STEP_Y'), '{:.0f}')
    put('VbDetect', const(pmx, 'VB_DETECT'), '{:.2f}')
    put('NoiseWindowS', const(pmx, 'STEADY_LEN'), '{:.0f}')                                    # command-noise window (build_dataset.protocol: STEADY_LEN before the first step)
    # rates: estimator.yaml (EKF), control.yaml (controller), lidar from the measured frame interval of the 11 Nov timing test (timing_before.json)
    put('EkfRateHz', en['rate'], '{:.0f}'); put('CtrlRateHz', cn['rate'], '{:.0f}')
    tj = json.load(open(os.path.expanduser('~/erdem_jackal_data/timing_fix/timing_before.json')))
    put('LidarRateHz', 1.0 / tj['cloud_check']['frame_interval_mean'], '{:.0f}')
    put('LidarTimeOffsetS', er['lidar_time_offset'], '{:.2f}')                                 # estimator_robot.yaml (the EKF's lidar time offset in all hardware runs)
    put('FloorLagS', tj['lidar_time_offset_floor'], '{:.3f}')                                 # timing_before.json: effective wheel->lidar lag on the floor, measurement only
    put('FloorGateS', abs(float(re.search(r'G = ([+-][0-9.]+) s', tj['criteria']['GATE']['detail']).group(1))), '{:.3f}')   # timing_before.json GATE: lidar stamps agree with the wheels
    # supervisor: control.yaml hold_time
    put('HoldTimeS', cs['hold_time'], '{:.1f}')
    # camera: OAK-D summary.json of the run folders (achieved fps), record_oakd.py --tag-size default (100 mm, the printed tags), exposure lock from summary.json
    fps = [json.load(open(p))['achieved_fps'] for p in glob.glob(f'{GT}/*_oakd/summary.json') if 'achieved_fps' in json.load(open(p))]
    put('CamFps', float(np.median(fps)), '{:.0f}')
    put('TagSizeMm', 1e3 * argparse_default(os.path.join(WS, 'docs', 'ground_truth', 'record_oakd.py'), '--tag-size'), '{:.0f}')
    exp = sorted({json.load(open(p)).get('exposure', '') for p in glob.glob(f'{GT}/*_oakd/summary.json') if not os.path.basename(os.path.dirname(p)).startswith('calib')} - {''})
    m = [re.search(r'manual (\d+) us ISO (\d+)', e) for e in exp]
    if m and all(m) and len({x.groups() for x in m}) == 1:
        put('CamExposureUs', m[0].group(1)); put('CamIso', m[0].group(2))
    # clock offsets robot - PC [ms], measured with analysis/lab_20261113/clock_offset.py (lab_notes_20261111.md, lab_notes_20261113.md; not stored in a data file)
    for k, v in (('ClockOffElevenA', '+658.0'), ('ClockOffElevenB', '+2.3'), ('ClockOffThirteenA', '-1.6'), ('ClockOffThirteenB', '-2.4'), ('ClockOffThirteenC', '-10.7')):
        put(k, v)
    put('ClockOffsetMs', 10.7, '{:.1f}')                                                       # largest |offset| on 13 Nov (lab_notes_20261113.md, 22:23 local)
    # box: lab_notes_20261113.md ("long box 300x120x25 mm lengthwise, left wheel track")
    put('BoxLengthMm', '300'); put('BoxWidthMm', '120'); put('BoxHeightMm', '25')
    put('TrackWidthMm', '376')      # wheel track of the Jackal J100 (platform specification), used for the roll a 25 mm box forces
    # box analysis: box_hits_20261113.py (hit threshold, command window, oscillation window; fault in the drop = laying .. hit + W_OSC), cluster_boot draws (this file)
    put('HitThreshold', const(bh, 'HIT_G'), '{:.0f}'); put('BoxWindowS', const(bh, 'W_CMD'), '{:.0f}')
    put('YawWinStartS', 0.3, '{:.1f}')                                                         # box_hits_20261113.hit_metrics: wlp = hit + 0.3 .. hit + W_OSC
    put('YawWinEndS', const(bh, 'W_OSC'), '{:.0f}'); put('FaultWindowS', const(bh, 'W_OSC'), '{:.0f}')
    import inspect
    put('BootDraws', str(inspect.signature(cluster_boot).parameters['B'].default))
    # controllers on the robot: profiles/tuned.yaml (PID, SMC lambda/q/phi, ADRC longitudinal), control.yaml (SMC k_x, lam_y; ADRC lateral), control_robot.yaml (feed-forward)
    p, s, a = tn['pid'], dict(cn['smc'], **tn['smc']), dict(cn['adrc'], **tn['adrc'])
    put('PidKp', p['kp_x'], '{:.3f}'); put('PidKi', p['ki_x'], '{:.3f}'); put('PidKd', p['kd_x'], '{:.3f}')
    put('LatWnDesign', p['wn'], '{:.1f}'); put('LatZetaDesign', p['zeta'], '{:.1f}')
    kx = s['q_x'] + s['k_x'] / s['phi_x']
    put('SmcLamX', s['lam_x'], '{:.2f}'); put('SmcKx', kx, '{:.3f}'); put('SmcPhiX', s['phi_x'], '{:.2f}')
    put('SmcPiKp', s['lam_x'] + kx, '{:.2f}'); put('SmcPiKi', s['lam_x'] * kx, '{:.2f}')       # eq. (6): kp = lam + K, ki = lam K
    put('SmcLamY', s['lam_y'], '{:.1f}')
    put('AdrcWcX', a['wc_x'], '{:.3f}'); put('AdrcWoX', a['wo_x'], '{:.2f}'); put('AdrcWoWc', a['wo_x'] / a['wc_x'], '{:.0f}')
    put('AdrcWcY', a['wc_y'], '{:.3f}'); put('AdrcWoY', a['wo_y'], '{:.2f}')
    put('FfTauS', rn['pid']['ff_filter_tau'], '{:.1f}')
    # PID-slow: ros2 param set on the robot (lab_notes_20261113.md, parameter timeline): pid.wn = the ADRC's lateral bandwidth adrc.wc_y (0.2262), pid.zeta 1.0
    put('PidSlowWn', a['wc_y'], '{:.3f}'); put('PidSlowZeta', 1.0, '{:.1f}')
    # tuning rule (sim_pareto.csv = pid_tuning_amax_table.csv): bound = the robot (baseline) PID's worst-case longitudinal Ms; relaxed bounds; a_max of the design column;
    # lateral worst-case Ms of the PID (design model; the SMC / ADRC lateral loops were matched to it, design/ms_rule/ms_rule.md); command-noise limit factor (tuned.yaml comment,
    # pid_tuning_amax.md: v_cmd std <= 1.5 x the robot PID's)
    sp = rd('sim_pareto.csv')
    rob = [r for r in sp if r['controller'] == 'robot PID' and r['a_max'] == '1.90'][0]
    put('ModMargin', 1.0 / fl(rob['Ms_long_wc']), '{:.2f}')     # modulus margin = 1 / Ms
    put('MsBound', fl(rob['Ms_long_wc']), '{:.3f}'); put('LatMsBound', fl(rob['Ms_lat_wc']), '{:.3f}')
    lim = sorted({fl(r['Ms_limit']) for r in sp if np.isfinite(fl(r['Ms_limit']))})
    put('MsRelaxLo', lim[1], '{:.1f}'); put('MsRelaxHi', lim[-1], '{:.1f}')
    put('AmaxTuned', ts['limits']['a_max'], '{:.1f}'); put('CmdStdFactor', 1.5, '{:.1f}')
    # lag sensitivity: Ms level, grid (sim_lag.csv), Gazebo delay (gz_delay.csv)
    put('LagMsLimit', LAG_MS_LIMIT, '{:.0f}')
    dl = [fl(r['delta']) for r in rd('sim_lag.csv')]
    put('LagGridMinMs', 1e3 * min(dl), '{:.0f}'); put('LagGridMaxMs', 1e3 * max(dl), '{:.0f}')
    put('GzDelayMs', max(fl(r['delay_ms']) for r in rd('gz_delay.csv')), '{:.0f}')
    # runs
    put('NRunsPidSlow', str(sum(1 for r in runs if r['controller'] == 'pidslow')))
    put('NBoxRunsCam', str(sum(1 for r in runs if r['kind'] == 'box' and r['date'] == '2026-11-13' and r['camera'] == '1')))
    put('NRunsCam', str(sum(1 for r in runs if r['camera'] == '1')))
    # PID-slow belt start against the tuned PID's runs at the same console setting (bs_cut.csv: lidar x error, belt start to the first other disturbance;
    # runs whose first speed change came less than BS_MIN_S after the belt start have no value)
    bcut = {r['label']: fl(r['bs_x_peak_cut_mm']) for r in rd('bs_cut.csv')}
    tp = [abs(bcut[r['label']]) for r in runs if r['controller'] == 'pid' and r['kind'] != 'fast' and np.isfinite(bcut[r['label']])]
    ps_ = sorted(abs(bcut[r['label']]) for r in runs if r['controller'] == 'pidslow')
    put('PidTunedBsMin', min(tp), '{:.1f}'); put('PidTunedBsMax', max(tp), '{:.1f}'); put('NRunsPidTunedBs', str(len(tp)))
    put('PidSlowBsA', ps_[0], '{:.1f}'); put('PidSlowBsB', ps_[-1], '{:.1f}')
    # box: lateral peak-to-peak (lidar, all hits; camera, hits with a recording), barrier in the drop
    F = [h for h in hits if h['group'] == 'fast']; S = [h for h in hits if h['group'] == 'slow']
    a_, b_ = [fl(h['lid_lat_p2p']) for h in F], [fl(h['lid_lat_p2p']) for h in S]
    put('BoxLatPpFast', np.mean(a_), '{:.0f}'); put('BoxLatPpSlow', np.mean(b_), '{:.0f}')
    put('BoxLatPpP', float(mannwhitneyu(a_, b_, alternative='two-sided', method='exact').pvalue), '{:.2f}')
    ca, cb = [fl(h['cam_lat_p2p']) for h in F if np.isfinite(fl(h['cam_lat_p2p']))], [fl(h['cam_lat_p2p']) for h in S if np.isfinite(fl(h['cam_lat_p2p']))]
    la, lb = [fl(h['lid_lat_p2p']) for h in F if np.isfinite(fl(h['cam_lat_p2p']))], [fl(h['lid_lat_p2p']) for h in S if np.isfinite(fl(h['cam_lat_p2p']))]
    put('BoxCamLatPpFast', np.mean(ca), '{:.0f}'); put('BoxCamLatPpSlow', np.mean(cb), '{:.0f}')
    put('BoxCamLidLatPpFast', np.mean(la), '{:.0f}'); put('BoxCamLidLatPpSlow', np.mean(lb), '{:.0f}')
    put('BoxCamHitsFast', str(len(ca))); put('BoxCamHitsSlow', str(len(cb)))
    bf, bs = sum(int(h['barrier_d']) for h in F), sum(int(h['barrier_d']) for h in S)
    put('BoxBarrierHitsFast', f'{bf}/{len(F)}'); put('BoxBarrierHitsSlow', f'{bs}/{len(S)}'); put('BoxBarrierHitP', fisher(bf, len(F), bs, len(S)), '{:.2f}')
    put('BoxTiltFast', np.mean([fl(h['imu_tilt']) for h in F]), '{:.1f}'); put('BoxTiltSlow', np.mean([fl(h['imu_tilt']) for h in S]), '{:.1f}')
    # steady lateral position, one window for every run: belt start + 12 s .. 2 s before the first disturbance (steady_lateral.csv, build_dataset.steady_lateral)
    sl = {r['label']: r for r in rd('steady_lateral.csv')}
    put('SteadyStartS', const(os.path.join(ROOT, 'scripts', 'build_dataset.py'), 'STEADY_START'), '{:.0f}')
    put('SteadyEndGapS', const(os.path.join(ROOT, 'scripts', 'build_dataset.py'), 'STEADY_END_GAP'), '{:.0f}')
    # SMC on hardware: largest |s_x| over all SMC runs (smc_layer.csv) against the boundary layer phi_x
    if os.path.isfile(os.path.join(DATA, 'smc_layer.csv')):
        sm = rd('smc_layer.csv')
        put('SmcSxMax', max(fl(r['sx_abs_max_m']) for r in sm), '{:.2f}'); put('NRunsSmc', str(len(sm)))
    put('PidSlowYMeanRone', fl(sl['box25_pidslow_r1']['y_mean_mm']), '{:+.1f}'); put('PidSlowYMeanRtwo', fl(sl['box25_pidslow_r2']['y_mean_mm']), '{:+.1f}')
    ad1 = [fl(r['y_mean_mm']) for r in sl.values() if r['controller'] == 'adrc' and r['kind'] == 'protocol']
    put('AdrcYMeanOneLo', min(ad1), '{:+.1f}'); put('AdrcYMeanOneHi', max(ad1), '{:+.1f}')
    put('AdrcYMeanFast', fl(sl['fast15_adrc_r1']['y_mean_mm']), '{:+.1f}')
    put('AdrcYStdSteady', np.mean([fl(r['y_std_mm']) for r in sl.values() if r['controller'] == 'adrc']), '{:.1f}')
    # camera against lidar at the belt start (cam_lidar.csv): runs, how often the camera peak is larger, largest difference, RMS range
    cl = [r for r in rd('cam_lidar.csv') if np.isfinite(fl(r['lid_bs_peak_mm']))]       # runs with a belt-start window (bs_cut.csv)
    assert all(abs(fl(r['lid_minus_bscut_mm'])) < 0.05 for r in cl)                        # Table A.1 lidar column = Table F.1 belt-start peak
    med = lambda key, c: float(np.median([abs(fl(r[key])) for r in cl if r['controller'] == c]))
    order = lambda key: sorted(('pid', 'smc', 'adrc'), key=lambda c: med(key, c))
    assert order('cam_bs_peak_mm') == order('lid_bs_peak_mm') == ['pid', 'smc', 'adrc']   # text: the camera gives the same ranking
    for c in ('pid', 'smc', 'adrc'):
        put(f'CamMed{word(c)}', med('cam_bs_peak_mm', c), '{:.0f}'); put(f'LidMed{word(c)}', med('lid_bs_peak_mm', c), '{:.0f}')
    # session S2 (13 Nov) belt starts (bs_cut.csv: box, faster and random runs): same ranking as the protocol runs of S1
    bcs = [r for r in rd('bs_cut.csv') if np.isfinite(fl(r['bs_x_peak_cut_mm'])) and {x['label']: x for x in runs}[r['label']]['date'] == '2026-11-13']
    m2 = {c: float(np.median([abs(fl(r['bs_x_peak_cut_mm'])) for r in bcs if r['controller'] == c])) for c in ('pid', 'smc', 'adrc')}
    assert m2['pid'] < m2['smc'] < m2['adrc']
    for c in ('pid', 'smc', 'adrc'):
        put(f'StwoBs{word(c)}', m2[c], '{:.0f}'); put(f'NStwoBs{word(c)}', str(sum(1 for r in bcs if r['controller'] == c)))
    put('CamLidNRuns', str(len(cl)))
    put('CamLargerN', str(sum(1 for r in cl if abs(fl(r['cam_bs_peak_mm'])) > abs(fl(r['lid_bs_peak_mm'])))))
    dd = [abs(fl(r['cam_bs_peak_mm'])) - abs(fl(r['lid_bs_peak_mm'])) for r in cl]
    put('CamLidPeakDiffMin', min(dd), '{:+.1f}'); put('CamLidPeakDiffMax', max(dd), '{:+.1f}')
    rr = [fl(r['cam_minus_lid_rms_mm']) for r in cl]
    put('CamLidRmsLo', min(rr), '{:.1f}'); put('CamLidRmsHi', max(rr), '{:.1f}')
    # lateral loop: generated report of analysis/lateral/lateral_validation.py (A4 table: simplified lateral model on the design and the identified plant)
    lv = os.path.join(WS, 'analysis', 'lateral', 'results', 'lateral_validation.md')
    dn = {r[1]: r for r in md_table_rows(lv, 'design nominal')}
    idf = {r[1]: r for r in md_table_rows(lv, 'identified (k') if not r[0].startswith('identified, lag')}
    idd = {r[1]: r for r in md_table_rows(lv, 'identified, lag as dead time')}
    mm = re.search(r'tau ([0-9.]+), T ([0-9.]+)', dn['pid'][0])
    put('DesignYawTauS', float(mm.group(1)), '{:.3f}'); put('DesignYawDeadS', float(mm.group(2)), '{:.2f}')
    ms_id = [float(t[c][3]) for t in (idf, idd) for c in ('pid', 'smc', 'adrc')]
    put('LatMsIdLo', min(ms_id), '{:.1f}'); put('LatMsIdHi', max(ms_id), '{:.1f}')
    put('LatMsIdPidSlow', float(idf['pidslow'][3]), '{:.2f}')
    put('LatMsSimpleDesignPid', float(dn['pid'][3]), '{:.2f}')
    for c, nm in (('pid', 'Pid'), ('smc', 'Smc'), ('adrc', 'Adrc'), ('pidslow', 'PidSlow')):
        put(f'LatWc{nm}', float(idf[c][4]), '{:.2f}')
    st = [r for r in rd('../../analysis/lateral/results/lateral_steady.csv') if r['group'] in ('pid', 'smc', 'pidbase') and not r['label'].startswith('box')] \
        if os.path.isfile(os.path.join(WS, 'analysis/lateral/results/lateral_steady.csv')) else []
    put('LatModeHz', float(np.median([fl(r['f_peak']) for r in st])), '{:.2f}')


if __name__ == '__main__':
    main()
