% Exports the top level and every subsystem of ~/treadmill_matlab/simulink/station_keeping.slx as PNG (print -s, no screenshot).
%   matlab -batch "run('docs/report/diagrams/export_simulink.m')"     (from ~/erdem_jackal_ws; build.sh calls it only when asked)
out = fullfile(fileparts(mfilename('fullpath')), '..', 'figures', 'raw_simulink');
if ~isfolder(out), mkdir(out); end
mdl = 'station_keeping';
load_system(fullfile(getenv('HOME'), 'treadmill_matlab', 'simulink', [mdl '.slx']));
systems = [{mdl}, strcat([mdl '/'], {'Belt', 'Disturbance', 'Actuator', 'Robot', 'Lidar', 'Wheels_IMU', 'Estimator', 'Ideal_state', 'Controller'})];
for i = 1:numel(systems)
    name = strrep(systems{i}, '/', '_');
    print(['-s' systems{i}], '-dpng', '-r200', fullfile(out, ['slx_' name '.png']));
    fprintf('%s\n', name);
end
close_system(mdl, 0);
