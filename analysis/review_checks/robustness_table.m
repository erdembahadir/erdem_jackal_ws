function R = robustness_table(outcsv)
%ROBUSTNESS_TABLE Peak |S| (Ms), peak |T|, peak |K S| (x-measurement noise -> v_cmd) and delay margin of the tuned PID, SMC (PI equivalent),
%   ADRC (linearized) and the baseline (robot) PID, on the existing longitudinal design models (no new model, no new tuning):
%     design cases   nominal / steps / sysid_upper actuator lags at delta 0 (design/timing/cache, 1.0 km/h, EKF lidar offset 0.19 s, FF low-pass 0.3 s)
%     S1 case        s1_floor (tau 0.035 s, T 0.025 s) from simulink/tools/pid_tuner/pt_plants_s1 (as design/timing/ms_s1_floor.m)
%   Run from the treadmill_matlab root:  matlab -sd ~/treadmill_matlab -batch "run('<this file>')"  (or robustness_table(<csv>)).
%   Loop = the longitudinal loop with the lateral loop closed (Lv of pt_fast); S = 1/(1+Lv), T = Lv/(1+Lv) (negative-feedback L).
%   K S (peak over w <= 2 pi 5 rad/s only): noise n added to the x estimate (estimate [8] row 1) -> v_cmd with BOTH loops closed: u = (I - K G)^-1 K e1 n (positive-feedback
%   convention of pt_fast), row 1. Units 1/s (m/s per m). The noise enters AFTER the EKF (at the controller input), not at the lidar.
if nargin < 1, outcsv = fullfile(fileparts(mfilename('fullpath')), 'robustness_table.csv'); end
T = tm_common(); C = rb_common();
gP = C.ctrl.pid_new;  gP.ff_tau = 0.3;
gB = C.ctrl.robot_old; gB.ff_tau = 0.3;
gS = C.ctrl.smc_new; gp = gS; gp.ctrl_sel = 1; gp.kp_x = gS.pi_equiv(1); gp.ki_x = gS.pi_equiv(2); gp.kd_x = 0; gp.ff_tau = 0.3;
gA = C.ctrl.adrc_new;
s0 = load(fullfile(T.cache, 'plant_nominal_d+000.mat')); pl0 = s0.pl;
P = pt_apply(pl0.P, gA); P.lin_exact_delay = true; P.lin_split = true;
SA = sk_linearize(P, pl0.vb0); KA = SA.K;
PL = {}; grp = {};
for cs = T.cases
    s = load(fullfile(T.cache, sprintf('plant_%s_d+000.mat', cs{1}))); PL{end + 1} = pt_prepare(s.pl); grp{end + 1} = 'design'; %#ok<AGROW>
end
S1 = pt_prepare(pt_plants_s1(1.0, true));
PL{end + 1} = S1(1); grp{end + 1} = 'S1'; PL{end}.name = 's1_floor';
rows = {};
names = {'tuned PID', 'SMC (PI equiv.)', 'ADRC', 'baseline PID'};
for i = 1:numel(PL)
    pl = PL{i};
    for c = 1:4
        switch c
            case 1, F = pt_fast(pl, gP);  Kf = kpid(pl, gP);
            case 2, F = pt_fast(pl, gp);  Kf = kpid(pl, gp);
            case 3, F = pt_fast_K(pl, KA);       Kf = freqresp(KA, pl.w);
            case 4, F = pt_fast(pl, gB);  Kf = kpid(pl, gB);
        end
        Tf = abs(F.Lv ./ (1 + F.Lv)); [tp, it] = max(Tf);
        ks = zeros(1, numel(pl.w));
        for k = 1:numel(pl.w)
            M = Kf(:, :, k) * pl.Gf(:, :, k);
            u = (eye(2) - M) \ Kf(:, 1, k);
            ks(k) = abs(u(1));
        end
        lim = pl.w <= 2 * pi * 5;                         % <= 5 Hz (Nyquist of the 10 Hz lidar pose); the noise is injected at the x estimate
        [kp, ik] = max(ks(lim)); wl = pl.w(lim); wks = wl(ik);
        rows(end + 1, :) = {names{c}, grp{i}, pl.name, F.long(6), F.long(7), tp, pl.w(it), kp, wks, F.long(5)}; %#ok<AGROW>
    end
end
R = cell2table(rows, 'VariableNames', {'controller', 'group', 'case', 'Ms', 'w_Ms_rad_s', 'T_peak', 'w_T_rad_s', 'KS_peak_1_s', 'w_KS_rad_s', 'stable'});
writetable(R, outcsv);
disp(R);
end

function Kf = kpid(pl, g)
% controller K (2 x 8 x n) of pt_fast's analytic PID law: row 1 v_cmd from [x (1), v_b (4), v_wheel (8)], row 2 w_cmd from [y (2), yaw (3)]
dt = pl.P.Ts.ctrl; r = round(dt / pl.Ts); z = exp(1i * pl.w * pl.Ts); zc = z.^r;
Kx = -g.kp_x - g.ki_x * dt ./ (zc - 1);
if g.ff_tau > 0, a = dt / (g.ff_tau + dt); Kff = a * zc ./ (zc - (1 - a)); else, Kff = ones(size(zc)); end
Ky = -(g.wn^2 / pl.vb0) - g.ki_y * dt ./ (zc - 1);
Kyaw = -2 * g.zeta * g.wn * ones(size(zc));
n = numel(pl.w); Kf = zeros(2, 8, n);
Kf(1, 1, :) = Kx; Kf(1, 4, :) = Kff;
if isfield(g, 'kd_x') && g.kd_x ~= 0
    ad = dt / (abs(g.kd_x) / max(g.kp_x, 1e-6) / g.d_N + dt);
    Kd = -g.kd_x * ad * zc ./ (zc - (1 - ad));
    Kf(1, 8, :) = Kd; Kf(1, 4, :) = reshape(Kff - Kd, 1, 1, []);
end
Kf(2, 2, :) = Ky; Kf(2, 3, :) = Kyaw;
end
