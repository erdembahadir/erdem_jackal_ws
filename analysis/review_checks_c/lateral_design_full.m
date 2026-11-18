% Item 4 (round c): lateral worst-case Ms in the full design model (station_keeping.slx linearised with the EKF, exact dead time) with ablations.
% Run: matlab -sd ~/treadmill_matlab -batch "run('<path>/lateral_design_full.m')"   (reads treadmill_matlab; writes lateral_design_full.csv next to this file)
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
root = '/home/erdem/treadmill_matlab'; sl = fullfile(root, 'simulink');
addpath(sl, fullfile(sl, 'tools'), fullfile(sl, 'blocks'), fullfile(sl, 'comparison'));
A0 = sk_actuator_cases(); cases = {'nominal', 'steps', 'sysid_upper'};
rows = {};
function r = ms(P, cname, A0, post)
    if nargin < 4, post = @(Q) Q; end
    mod = A0{strcmp(A0(:, 1), cname), 2}; P = mod(P); P = post(P); P.lin_exact_delay = true; P.est_mode = 1;
    if isfield(P, 'ablate_est2') && P.ablate_est2, P.est_mode = 2; end
    S = sk_linearize(P, 0.278); r = sk_loop_margins(S.Lw);   % [PM wcp DM GM stable Ms wMs]
end
add = @(tag, c, r) {tag, c, r(6), r(7), r(1), r(3), r(4), r(5)};
function P = adrc(wc, wo), P = params_robot(); P.ctrl_sel = 3; P.adrc.wc_y = wc; P.adrc.wo_y = wo; end
function P = pid(wn, z, ki), P = params_robot(); P.ctrl_sel = 1; P.ctrl.wn = wn; P.ctrl.zeta = z; P.ctrl.ki_y = ki; end
% 1 stored design points, all three lag cases
for c = cases
    rows(end + 1, :) = add('PID wn 1 zeta 0.8', c{1}, ms(pid(1.0, 0.8, 0), c{1}, A0));
    rows(end + 1, :) = add('ADRC wc 0.2262 wo 1.131', c{1}, ms(adrc(0.2262, 1.131), c{1}, A0));
end
% 2 ablations of the ADRC at the sysid upper corner
c = 'sysid_upper';
W = {@(Q) Q, 'all elements';
     @(Q) setfield(Q, 'ablate_est2', true), 'ideal state (no EKF, no lidar)';
     @(Q) sk_timing(setfield(Q, 'lidar', setfield(Q.lidar, 'stamp_to_arrival', Q.lidar.stamp_error - Q.sens.mcu_delay + 0.002))), 'lidar latency 2 ms (was 42)';
     @(Q) setfield(Q, 'act', setfield(Q.act, 'w_tau', 0.001)), 'yaw actuator lag 1 ms (was 125)';
     @(Q) sk_timing(setfield(Q, 'act', setfield(Q.act, 'w_T', Q.sens.mcu_delay))), 'yaw physical dead time 0 (T = MCU 80 ms, was 100)';
     @(Q) sk_timing(setfield(Q, 'act', setfield(setfield(Q.act, 'w_tau', 0.001), 'w_T', Q.sens.mcu_delay))), 'lag 1 ms and physical dead time 0';
     @(Q) setfield(setfield(Q, 'ablate_est2', true), 'act', setfield(setfield(Q.act, 'w_tau', 0.001), 'w_T', 0.0)), 'ideal state, lag 1 ms, no delay (T 0)'};
for k = 1:size(W, 1), rows(end + 1, :) = add(['ADRC ablation: ' W{k, 2}], c, ms(adrc(0.2262, 1.131), c, A0, W{k, 1})); end
for k = [1 4 5 6], rows(end + 1, :) = add(['PID wn 1 zeta 0.8 ablation: ' W{k, 2}], c, ms(pid(1.0, 0.8, 0), c, A0, W{k, 1})); end
rows(end + 1, :) = add('ADRC wo 0.001 (ESO effectively off)', c, ms(adrc(0.2262, 0.001), c, A0));
rows(end + 1, :) = add('PID wn 0.2262 zeta 1 (= ADRC with ESO off)', c, ms(pid(0.2262, 1.0, 0), c, A0));
for wo = [0.5 0.8 1.5 2.0 3.0], rows(end + 1, :) = add(sprintf('ADRC wc 0.2262 wo %.3f', wo), c, ms(adrc(0.2262, wo), c, A0)); end
for wc = [0.1 0.15 0.3 0.45 0.6], rows(end + 1, :) = add(sprintf('ADRC wc %.3f wo/wc 5', wc), c, ms(adrc(wc, 5 * wc), c, A0)); end
% 3 PID-slow with the lateral integrator, all three lag cases
for z = [1.0 0.8], for ki = [0 0.005 0.01], for cc = cases
    rows(end + 1, :) = add(sprintf('PID-slow wn 0.2262 zeta %.1f ki_y %.3f', z, ki), cc{1}, ms(pid(0.2262, z, ki), cc{1}, A0));
end, end, end
T = cell2table(rows, 'VariableNames', {'design', 'lag_case', 'lat_Ms', 'w_Ms_rad_s', 'PM_deg', 'DM_s', 'GM_dB', 'stable'});
writetable(T, fullfile(here, 'lateral_design_full.csv')); disp(T);
