function R = realistic_pareto(family, nseeds)
%REALISTIC_PARETO Item 3 (equal noise budget): the Ms 1.455, a_max 1.9 design sweeps of Fig. 3 re-simulated with the hardware-calibrated realistic noise
%   model (design/pid_tuning_amax/robustness/results/noise_check.mat N.calib: lidar white noise + 0.5 s wander) on the worst lag case (sysid_upper), 1.0 km/h,
%   seeds 1..nseeds (default 3, the seed set of noise_check). The gains of every swept point are taken from the stored sweep (cell_a190_ms1455_{PI,PID}.mat X(k).g,
%   smc_adrc/{SMC,ADRC}_ms1455_a190*.mat T.X(k).g): NO new search. Peak = mean over the seeds of the |belt-start x peak| (per-seed signed values also written), std = v_cmd std (20 s before the first step) mean over seeds.
%   family: 'PI' | 'PID' | 'SMC' | 'ADRC' | 'ROBOT' (robot PID reference). Writes realistic_pareto_<family>.csv next to this file; resumable per point.
%   Run:  matlab -sd ~/treadmill_matlab -batch "realistic_pareto('PID')"
if nargin < 2, nseeds = 3; end
maxNumCompThreads(4);
here = fileparts(mfilename('fullpath'));
res = fullfile(fileparts(which('rb_common')), '..', 'results');
nc = load(fullfile(fileparts(which('rb_common')), 'results', 'noise_check.mat')); best = nc.N.calib;
mod = @(P) lidar_noise(P, best(1), best(2));
X = {}; lab = {}; shp = {};
switch family
    case {'PI', 'PID'}
        Q = load(fullfile(res, sprintf('cell_a190_ms1455_%s.mat', family))); c = Q.cell;
        for k = 1:numel(c.X)
            if isfinite(c.X(k).peak) && ~isempty(c.X(k).g), X{end + 1} = c.X(k).g; shp{end + 1} = sprintf('%.4g;%.4g', c.X(k).r, c.X(k).Td); lab{end + 1} = c.X(k); end %#ok<AGROW>
        end
        chosen = [c.best.r c.best.Td];
    case {'SMC', 'ADRC'}
        if strcmp(family, 'SMC'), files = {'SMC_ms1455_a190.mat'}; else, files = {'ADRC_ms1455_a190_grid48.mat', 'ADRC_ms1455_a190_grid100.mat'}; end
        seen = [];
        for f = files
            Q = load(fullfile(res, 'smc_adrc', f{1}));
            for k = 1:numel(Q.T.X)
                x = Q.T.X(k);
                if isfinite(x.peak) && ~isempty(x.g) && ~any(abs(seen - round(x.shape, 3)) < 1e-9)
                    seen(end + 1) = round(x.shape, 3); X{end + 1} = x.g; shp{end + 1} = sprintf('%.4g', x.shape); lab{end + 1} = x; end %#ok<AGROW>
            end
        end
        chosen = [];
    case 'ROBOT'
        C = rb_common(); X = {C.ctrl.robot_old}; shp = {'robot'}; lab = {struct('peak', NaN, 'std', NaN, 'ms', 1.455)};
        chosen = [];
end
out = fullfile(here, sprintf('realistic_pareto_%s.csv', family));
fid = fopen(out, 'w');
fprintf(fid, 'controller,shape,Ms,peak_design_mm,std_design_mms,peak_real_mm,std_real_mms,ss_x_rms_real_mm,chosen,peak_seed1_mm,peak_seed2_mm,peak_seed3_mm\n');
for k = 1:numel(X)
    t = tic;
    S = struct('kmh', 1.0, 'case', 'sysid_upper', 'offset', true, 'mod', mod);
    clear m
    for s = 1:nseeds, Rr = pt_simulate(X{k}, S, s); m(s) = Rr.m; end %#ok<AGROW>
    pk = mean(abs([m.bs_x_peak_mm])); pks = [m.bs_x_peak_mm]; sd = mean([m.cmd_v_std_mms]); rm = mean([m.ss_x_rms_mm]);
    ch = 0; if ~isempty(chosen) && isfield(lab{k}, 'r') && abs(lab{k}.r - chosen(1)) < 1e-9 && abs(lab{k}.Td - chosen(2)) < 1e-9, ch = 1; end
    if any(strcmp(family, {'SMC', 'ADRC'})) && ((strcmp(family, 'SMC') && abs(lab{k}.shape - 1.8166) < 1e-3) || (strcmp(family, 'ADRC') && abs(lab{k}.shape - 48) < 1e-3)), ch = 1; end
    fprintf(fid, '%s,%s,%.4f,%.3f,%.4f,%.3f,%.4f,%.4f,%d,%.3f,%.3f,%.3f\n', family, shp{k}, lab{k}.ms, lab{k}.peak, lab{k}.std, pk, sd, rm, ch, pks(1), pks(2), pks(3));
    fprintf('%s %s: peak %.1f std %.2f (%.0f s)\n', family, shp{k}, pk, sd, toc(t));
end
fclose(fid);
end

function P = lidar_noise(P, nxy, wx)
P.lidar.noise_xy = nxy;
P.lidar.wander_x = wx;
P.lidar.wander_y = wx * 0.53 / 0.66;
end
