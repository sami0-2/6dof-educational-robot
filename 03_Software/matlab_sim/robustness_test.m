%ROBUSTNESS_TEST  How PID and computed torque cope with a wrong model.
%
%   Both controllers use the arm's dynamic model (PID for gravity
%   compensation, computed torque for everything). In reality the model is
%   never exact. This script gives the controller a WRONG belief and runs
%   the simulated (true) arm:
%
%     exact          controller model = plant (reference case)
%     mass -20 %     controller thinks every link is 20 % lighter
%     mass +20 %     controller thinks every link is 20 % heavier
%     payload        0.5 kg design payload on the flange, controller unaware
%     mass -20 % + payload   both at once (worst: the arm is heavier than
%                    believed in every respect)
%
%   Trajectories: 'hold' and 'waypoints' for both controllers, 'fast' for
%   computed torque only (PID already loses control there with an exact
%   model, see compare_controllers).
%
%   Writes 05_Media/controller/robustness.csv and robustness_*.png.
%
%   Run from this folder:  robustness_test      (about 20 minutes)
%
%   See also SIMULATE_CONTROLLER, CONTROL_PARAMS, COMPARE_CONTROLLERS.

clear; clc;
act = actuator_params();
outDir = fullfile('..', '..', '05_Media', 'controller');
if ~exist(outDir, 'dir'), mkdir(outDir); end

%% 1. Cases
cases = struct('name', {}, 'opts', {});
cases(1).name = 'exact';            cases(1).opts = struct();
cases(2).name = 'mass -20 %';       cases(2).opts = struct('model', struct('massScale', 0.8));
cases(3).name = 'mass +20 %';       cases(3).opts = struct('model', struct('massScale', 1.2));
cases(4).name = 'payload';          cases(4).opts = struct('payloadMass', act.payloadMass);
cases(5).name = 'mass -20 % + payload';
cases(5).opts = struct('model', struct('massScale', 0.8), 'payloadMass', act.payloadMass);

runs = {'hold', 'pid'; 'hold', 'ctc'; 'waypoints', 'pid'; 'waypoints', 'ctc'; 'fast', 'ctc'};

%% 2. Simulate
rows = {};
R = cell(size(runs,1), numel(cases));
for i = 1:size(runs,1)
    for c = 1:numel(cases)
        fprintf('%s on %s, %s ...\n', upper(runs{i,2}), runs{i,1}, cases(c).name);
        r = simulate_controller(runs{i,2}, runs{i,1}, [], cases(c).opts);
        R{i,c} = r;
        rows(end+1,:) = {runs{i,1}, upper(runs{i,2}), cases(c).name, ...
            max(r.maxErrDeg), r.rmsToolErrMm, r.maxToolErrMm, ...
            max(r.peakTorqueUse), max(r.satPct)}; %#ok<SAGROW>
    end
end

T = cell2table(rows, 'VariableNames', {'trajectory', 'controller', 'model_error', ...
    'max_joint_err_deg', 'rms_tool_err_mm', 'max_tool_err_mm', 'peak_torque_use', 'saturated_pct'});
fprintf('\n');
disp(T);
writetable(T, fullfile(outDir, 'robustness.csv'));

%% 3. Plots
% (a) Worst tool error per case, every controller/trajectory pair (log scale)
M = reshape(T.max_tool_err_mm, numel(cases), [])';     % runs x cases
fig = figure('Visible', 'off', 'Position', [100 100 1000 450]);
ax = axes(fig);
b = bar(ax, categorical(compose('%s / %s', upper(string(runs(:,2))), string(runs(:,1))), ...
        compose('%s / %s', upper(string(runs(:,2))), string(runs(:,1)))), M);
set(ax, 'YScale', 'log'); grid(ax, 'on');
ylabel(ax, 'max tool position error (mm)');
legend(ax, b, {cases.name}, 'Location', 'northwest');
title(ax, 'Robustness: worst flange error with a wrong controller model');
exportgraphics(fig, fullfile(outDir, 'robustness_summary.png'), 'Resolution', 150);
close(fig);

% (b) Tool error over time for each case, per run
colors = lines(numel(cases));
fig = figure('Visible', 'off', 'Position', [100 100 1200 700]);
tl = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact');
for i = 1:size(runs,1)
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    for c = 1:numel(cases)
        r = R{i,c};
        plot(ax, r.t, 1000*r.eTool, 'Color', colors(c,:), 'DisplayName', cases(c).name);
    end
    title(ax, sprintf('%s / %s', upper(runs{i,2}), runs{i,1}));
    xlabel(ax, 't (s)'); ylabel(ax, 'tool error (mm)');
    if i == 1, legend(ax, 'Location', 'best'); end
end
title(tl, 'Flange position error with a wrong controller model');
exportgraphics(fig, fullfile(outDir, 'robustness_tool_error.png'), 'Resolution', 150);
close(fig);
fprintf('Results and plots saved in %s\n', outDir);
