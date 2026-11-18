function R = noise_paths(outcsv)
%NOISE_PATHS Peak gain (<= 5 Hz) of two measurement-noise paths to the speed command v_cmd, on the existing longitudinal design / S1 models
%   (same plants, gains and conventions as robustness_table.m; both loops closed, no new model):
%     lidar x noise  [m]   -> v_cmd [m/s]  : noise added at the lidar pose x INPUT of the linear EKF (sk_ekf_linear column 1), so the EKF's
%                                            filtering (and its 10 Hz-spread R) is included. Unit 1/s.
%     wheel-speed noise [m/s] -> v_cmd [m/s]: noise added at the v_wheel INPUT of the linear EKF (column 10; it also feeds est(8), the PID's D term). Unit 1.
%   u = (I - K G)^-1 K E_n n  (pt_fast positive-feedback convention), row 1. Peak over w <= 2 pi 5 rad/s.
%   Run:  matlab -sd ~/treadmill_matlab -batch "run('<this file>')"
if nargin < 1, outcsv = fullfile(fileparts(mfilename('fullpath')), 'noise_paths.csv'); end
maxNumCompThreads(4);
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
    E = sk_ekf_linear(pl.P, pl.vb0);                 % 8 x 11, Ts = P.Ts.ekf
    Ef = freqresp(E, pl.w);                          % 8 x 11 x n
    for c = 1:4
        switch c
            case 1, Kf = kpid(pl, gP);
            case 2, Kf = kpid(pl, gp);
            case 3, Kf = freqresp(KA, pl.w);
            case 4, Kf = kpid(pl, gB);
        end
        kl = zeros(1, numel(pl.w)); kw = kl;
        for k = 1:numel(pl.w)
            M = Kf(:, :, k) * pl.Gf(:, :, k);
            A = eye(2) - M;
            u = A \ (Kf(:, :, k) * Ef(:, 1, k));  kl(k) = abs(u(1));
            u = A \ (Kf(:, :, k) * Ef(:, 10, k)); kw(k) = abs(u(1));
        end
        lim = pl.w <= 2 * pi * 5; wl = pl.w(lim);
        [pl_, i1] = max(kl(lim)); [pw_, i2] = max(kw(lim));
        rows(end + 1, :) = {names{c}, grp{i}, pl.name, pl_, wl(i1) / 2 / pi, pw_, wl(i2) / 2 / pi}; %#ok<AGROW>
    end
end
R = cell2table(rows, 'VariableNames', {'controller', 'group', 'case', 'lidar_x_to_vcmd_peak_1_s', 'f_lidar_Hz', 'wheel_to_vcmd_peak', 'f_wheel_Hz'});
writetable(R, outcsv);
disp(R);
end

function Kf = kpid(pl, g)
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
