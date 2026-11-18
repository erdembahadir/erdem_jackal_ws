function R = ms_stamp_error(outcsv)
%MS_STAMP_ERROR Longitudinal Ms of the tuned PID, SMC (PI equiv.), ADRC and baseline PID on the three design lag cases (1.0 km/h, FF low-pass 0.3 s)
%   with the lidar stamp error P.lidar.stamp_error = 0.05 s instead of 0.19 s (sk_timing: latency = 0.152 - stamp_error + mcu_delay, header offset = stamp_error - mcu_delay).
%   Variants: (ref) 0.19 / EKF offset 0.19 (design, delta 0); (a) stamp_error 0.05, EKF offset 0.19 (robot as run, delta -0.14); (b) stamp_error 0.05, EKF offset 0.05 (delta 0).
%   Plants re-linearized here (sk_linearize, exact delay, as lag_plants.m); ref is recomputed, not read from the cache, as a check.
T = tm_common(); C = rb_common();
gP = C.ctrl.pid_new; gP.ff_tau = 0.3; gB = C.ctrl.robot_old; gB.ff_tau = 0.3;
gS = C.ctrl.smc_new; gp = gS; gp.ctrl_sel = 1; gp.kp_x = gS.pi_equiv(1); gp.ki_x = gS.pi_equiv(2); gp.kd_x = 0; gp.ff_tau = 0.3;
gA = C.ctrl.adrc_new;
A = sk_actuator_cases(); P0 = params_robot();
P0 = pt_apply(P0, pt_defaults(P0), struct('offset', true, 'case', ''));
vb0 = T.kmh / 3.6; mdl = 'station_keeping';
if bdIsLoaded(mdl) && strcmp(get_param(mdl, 'FastRestart'), 'on'), set_param(mdl, 'FastRestart', 'off'); end
s0 = load(fullfile(T.cache, 'plant_nominal_d+000.mat')); pl0 = s0.pl;
P = pt_apply(pl0.P, gA); P.lin_exact_delay = true; P.lin_split = true;
SA = sk_linearize(P, pl0.vb0); KA = SA.K;
V = {'ref', 0.19, 0.19; 'a', 0.05, 0.19; 'b', 0.05, 0.05};
rows = {};
for v = 1:size(V, 1)
    for c = 1:numel(T.cases)
        k = find(strcmp(A(:, 1), T.cases{c}));
        Pa = A{k, 2}(P0);
        Pa.lidar.stamp_error = V{v, 2}; Pa.ekf.lidar_time_offset = V{v, 3};
        Pa.lin_exact_delay = true; Pa.lin_split = true;
        Sx = sk_linearize(Pa, vb0);
        pl = struct('name', T.cases{c}, 'vb0', vb0, 'G', Sx.G, 'Ts', Sx.Lv.Ts, 'P', Pa);
        pl = pt_prepare(pl);
        [~, info] = sk_ekf_linear(Pa, vb0);
        Fs = {pt_fast(pl, gP), pt_fast(pl, gp), pt_fast_K(pl, KA), pt_fast(pl, gB)};
        nm = {'tuned PID', 'SMC (PI equiv.)', 'ADRC', 'baseline PID'};
        for i = 1:4
            rows(end + 1, :) = {V{v, 1}, V{v, 2}, V{v, 3}, info.d, nm{i}, T.cases{c}, Fs{i}.long(6), Fs{i}.long(5)}; %#ok<AGROW>
        end
        fprintf('%s stamp_error %.2f offset %.2f case %s: d %+.3f, Ms %s\n', V{v, 1}, V{v, 2}, V{v, 3}, T.cases{c}, info.d, mat2str(cellfun(@(f) f.long(6), Fs), 4));
    end
end
R = cell2table(rows, 'VariableNames', {'variant', 'stamp_error_s', 'ekf_offset_s', 'ekf_d_s', 'controller', 'case', 'Ms', 'stable'});
writetable(R, outcsv);
end
