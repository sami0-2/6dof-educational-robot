%COMPARE_CONTROLLERS  Run PID and computed-torque control on every test trajectory.
%
%   For each trajectory ('hold', 'waypoints', 'fast') and each controller
%   ('pid', 'ctc') simulates arm_control.slx and reports:
%     joint error  : RMS and max over all joints (deg)
%     tool error   : RMS and max distance between the real and the reference
%                    flange position (mm)
%     torque use   : peak motor torque / driver limit, worst joint
%     saturation   : % of time any motor could not deliver the command
%
%   Writes 05_Media/controller/controller_comparison.csv and plots
%   (joint errors, tool error, motor torques) to 05_Media/controller/.
%
%   Run from this folder:  compare_controllers      (about 5-10 minutes)
%
%   See also SIMULATE_CONTROLLER, CONTROL_PARAMS, BUILD_ARM_CONTROL.

clear; clc;
[~, cfg] = robot_dh();
act = actuator_params();
trajs = {'hold', 'waypoints', 'fast'};
ctrls = {'pid', 'ctc'};
outDir = fullfile('..', '..', '05_Media', 'controller');
if ~exist(outDir, 'dir'), mkdir(outDir); end

R = struct();
rows = {};
for i = 1:numel(trajs)
    for k = 1:numel(ctrls)
        fprintf('Simulating %s on %s ...\n', upper(ctrls{k}), trajs{i});
        r = simulate_controller(ctrls{k}, trajs{i});
        R.(trajs{i}).(ctrls{k}) = r;
        rows(end+1,:) = {trajs{i}, upper(ctrls{k}), ...
            rad2deg(sqrt(mean(r.e(:).^2))), max(r.maxErrDeg), ...
            r.rmsToolErrMm, r.maxToolErrMm, max(r.peakTorqueUse), max(r.satPct)}; %#ok<SAGROW>
    end
end

T = cell2table(rows, 'VariableNames', {'trajectory', 'controller', 'rms_joint_err_deg', ...
    'max_joint_err_deg', 'rms_tool_err_mm', 'max_tool_err_mm', 'peak_torque_use', 'saturated_pct'});
fprintf('\n');
disp(T);
writetable(T, fullfile(outDir, 'controller_comparison.csv'));

%% Plots
colors = [0 0.447 0.741; 0.85 0.325 0.098];
for i = 1:numel(trajs)
    tr = trajs{i};
    % Joint errors
    fig = figure('Visible', 'off', 'Position', [100 100 1200 700]);
    tl = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact');
    for j = 1:6
        ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
        for k = 1:numel(ctrls)
            r = R.(tr).(ctrls{k});
            plot(ax, r.t, rad2deg(r.e(:,j)), 'Color', colors(k,:), 'DisplayName', upper(ctrls{k}));
        end
        title(ax, sprintf('J%d %s', j, cfg.jointNames{j}));
        xlabel(ax, 't (s)'); ylabel(ax, 'error (deg)');
        if j == 1, legend(ax, 'Location', 'best'); end
    end
    title(tl, sprintf('Joint tracking error, trajectory "%s"', tr));
    exportgraphics(fig, fullfile(outDir, sprintf('joint_error_%s.png', tr)), 'Resolution', 150);
    close(fig);

    % Tool error
    fig = figure('Visible', 'off', 'Position', [100 100 800 350]);
    ax = axes(fig); hold(ax, 'on'); grid(ax, 'on'); %#ok<LAXES> one new figure per trajectory
    for k = 1:numel(ctrls)
        r = R.(tr).(ctrls{k});
        plot(ax, r.t, 1000*r.eTool, 'Color', colors(k,:), 'DisplayName', upper(ctrls{k}));
    end
    xlabel(ax, 't (s)'); ylabel(ax, 'tool position error (mm)'); legend(ax, 'Location', 'best');
    title(ax, sprintf('Flange position error, trajectory "%s"', tr));
    exportgraphics(fig, fullfile(outDir, sprintf('tool_error_%s.png', tr)), 'Resolution', 150);
    close(fig);
end

% Motor torques on the demanding trajectory, against the driver limit
fig = figure('Visible', 'off', 'Position', [100 100 1200 700]);
tl = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact');
for j = 1:6
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    for k = 1:numel(ctrls)
        r = R.fast.(ctrls{k});
        plot(ax, r.t, r.uApplied(:,j), 'Color', colors(k,:), 'DisplayName', upper(ctrls{k}));
    end
    yline(ax, [-1 1]*act.Tpull0(j), 'k:', 'HandleVisibility', 'off');
    title(ax, sprintf('J%d %s', j, cfg.jointNames{j}));
    xlabel(ax, 't (s)'); ylabel(ax, 'motor torque (N\cdotm)');
    if j == 1, legend(ax, 'Location', 'best'); end
end
title(tl, 'Motor torque delivered, trajectory "fast" (dotted: driver limit)');
exportgraphics(fig, fullfile(outDir, 'motor_torque_fast.png'), 'Resolution', 150);
close(fig);
fprintf('Results and plots saved in %s\n', outDir);
