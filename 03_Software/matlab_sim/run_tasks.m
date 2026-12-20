%RUN_TASKS  Pick-and-place and spray painting, with PID and computed torque.
%
%   The task layer on top of the joint controller:
%     task (list of tool moves)  ->  plan_task (straight lines + IK + spline)
%     ->  joint reference  ->  joint controller (1 kHz)  ->  simulated arm
%   with the two-finger gripper (and its airbrush) on the flange.
%
%   1. Pick-and-place (task_pick_place): move the 50 mm cube from A to B,
%      turning it 90 deg. Judged by where the cube ends up and whether it
%      slipped in the fingers.
%   2. Painting (task_paint): spray the 400 x 500 mm canvas one colour.
%      Judged by the paint layer (spray_deposit), computed from where the
%      nozzle really went, against the same calculation on the planned path.
%
%   Writes 05_Media/tasks/task_results.csv and the plots pick_place.png,
%   paint_thickness.png, paint_path.png.
%
%   Run from this folder:  run_tasks      (about 40 minutes: the painting
%   task is 66 s of motion; simulating 1 s takes about 12 s)
%   To watch one run in Mechanics Explorer, from the MATLAB desktop:
%       r = simulate_controller('ctc', task_pick_place());
%
%   See also TASK_PICK_PLACE, TASK_PAINT, PLAN_TASK, SPRAY_DEPOSIT.

clear; clc;
W = workcell();
outDir = fullfile('..', '..', '05_Media', 'tasks');
if ~exist(outDir, 'dir'), mkdir(outDir); end
ctrls = {'pid', 'ctc'};
colors = [0 0.447 0.741; 0.85 0.325 0.098];

%% 1. Plan
refPP = task_pick_place();
refPaint = task_paint();
paintIdeal = spray_deposit(refPaint.t, refPaint.q, refPaint.spray);

%% 2. Simulate
rows = {};
for k = 1:2
    fprintf('Pick-and-place, %s ...\n', upper(ctrls{k}));
    r = simulate_controller(ctrls{k}, refPP);
    PP.(ctrls{k}) = r;
    zG = W.tableZ + W.obj.size/2;
    eEnd = 1000 * norm(r.cubeP(end,:) - [W.obj.placeXY zG]);
    yawEnd = rad2deg(atan2(r.cubeR(2,1,end), r.cubeR(1,1,end)));
    held = r.grip > 0.99;
    slip = 1000 * max(vecnorm(r.cubeP(held,:) - r.tcpP(held,:), 2, 2));
    rows(end+1,:) = {'pick_place', upper(ctrls{k}), r.maxToolErrMm, max(r.peakTorqueUse), ...
        max(r.satPct), eEnd, abs(yawEnd - rad2deg(W.obj.placeYaw)), slip, NaN, NaN, NaN, NaN}; %#ok<SAGROW>
end
for k = 1:2
    fprintf('Painting, %s ...\n', upper(ctrls{k}));
    r = simulate_controller(ctrls{k}, refPaint);
    r.paint = spray_deposit(r.t, r.q, interp1(refPaint.t, refPaint.spray, r.t, 'previous', 0));
    PA.(ctrls{k}) = r;
    S = r.paint;
    rows(end+1,:) = {'paint', upper(ctrls{k}), r.maxToolErrMm, max(r.peakTorqueUse), ...
        max(r.satPct), NaN, NaN, NaN, S.covPct, S.minPct, S.coveragePct, S.oversprayPct}; %#ok<SAGROW>
end
S = paintIdeal;
rows(end+1,:) = {'paint', 'planned path', 0, NaN, NaN, NaN, NaN, NaN, ...
    S.covPct, S.minPct, S.coveragePct, S.oversprayPct};

T = cell2table(rows, 'VariableNames', {'task', 'controller', 'max_tool_err_mm', 'peak_torque_use', ...
    'saturated_pct', 'cube_place_err_mm', 'cube_yaw_err_deg', 'cube_slip_mm', ...
    'paint_unevenness_pct', 'paint_thinnest_pct', 'paint_coverage_pct', 'overspray_pct'});
fprintf('\n'); disp(T);
writetable(T, fullfile(outDir, 'task_results.csv'));

%% 3. Plots: pick-and-place
fig = figure('Visible', 'off', 'Position', [100 100 1300 480]);
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal'); view(ax, 40, 25);
r = PP.ctc;
plot3(ax, refPP.tcp(:,1), refPP.tcp(:,2), refPP.tcp(:,3), 'k:', 'DisplayName', 'planned TCP');
plot3(ax, r.tcpP(:,1), r.tcpP(:,2), r.tcpP(:,3), 'Color', colors(2,:), 'DisplayName', 'TCP (CTC)');
plot3(ax, r.cubeP(:,1), r.cubeP(:,2), r.cubeP(:,3), 'r', 'LineWidth', 2, 'DisplayName', 'cube centre');
xlabel(ax, 'x (m)'); ylabel(ax, 'y (m)'); zlabel(ax, 'z (m)');
legend(ax, 'Location', 'northoutside'); title(ax, 'Paths (A at y < 0, B at y > 0)');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
for k = 1:2
    r = PP.(ctrls{k});
    plot(ax, r.t, 1000*r.eTool, 'Color', colors(k,:), 'DisplayName', upper(ctrls{k}));
end
yyaxis(ax, 'right'); plot(ax, refPP.t, refPP.grip, 'k--', 'DisplayName', 'gripper (0 open, 1 closed)');
ylabel(ax, 'gripper'); yyaxis(ax, 'left');
xlabel(ax, 't (s)'); ylabel(ax, 'tool position error (mm)');
set(ax, 'YScale', 'log'); ylim(ax, [1e-3 Inf]);   % the error is exactly 0 at t = 0
legend(ax, 'Location', 'northoutside'); title(ax, 'Tracking error');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
for k = 1:2
    r = PP.(ctrls{k});
    plot(ax, r.t, r.cubeP(:,3), 'Color', colors(k,:), 'DisplayName', ['cube height, ' upper(ctrls{k})]);
end
xlabel(ax, 't (s)'); ylabel(ax, 'cube centre height (m)');
legend(ax, 'Location', 'northoutside'); title(ax, 'Cube lifted and set down');
exportgraphics(fig, fullfile(outDir, 'pick_place.png'), 'Resolution', 150);
close(fig);

%% 4. Plots: painting
maps = {paintIdeal, PA.pid.paint, PA.ctc.paint};
names = {'planned path', 'PID', 'computed torque'};
fig = figure('Visible', 'off', 'Position', [100 100 1400 450]);
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact');
c = W.canvas.center; sz = W.canvas.size;
for i = 1:3
    S = maps{i};
    ax = nexttile(tl);
    imagesc(ax, S.y, S.x, S.H.'); axis(ax, 'xy', 'equal', 'tight'); hold(ax, 'on');
    rectangle(ax, 'Position', [c(2)-sz(2)/2, c(1)-sz(1)/2, sz(2), sz(1)], 'EdgeColor', 'w', 'LineWidth', 1.5);
    clim(ax, [0 1.3*W.spray.thickness]);
    xlabel(ax, 'y (m)'); ylabel(ax, 'x (m)');
    title(ax, sprintf('%s: unevenness %.1f %%, thinnest %.0f %%', names{i}, S.covPct, S.minPct));
end
cb = colorbar(ax); cb.Label.String = 'paint thickness (\mum)';
title(tl, sprintf('Paint layer (target %d \\mum; white: canvas edge)', W.spray.thickness));
exportgraphics(fig, fullfile(outDir, 'paint_thickness.png'), 'Resolution', 150);
close(fig);

fig = figure('Visible', 'off', 'Position', [100 100 1000 450]);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
plot(ax, refPaint.tcp(:,2), refPaint.tcp(:,1), 'k:', 'DisplayName', 'planned');
for k = 1:2
    r = PA.(ctrls{k});
    plot(ax, r.tcpP(:,2), r.tcpP(:,1), 'Color', colors(k,:), 'DisplayName', upper(ctrls{k}));
end
rectangle(ax, 'Position', [c(2)-sz(2)/2, c(1)-sz(1)/2, sz(2), sz(1)], 'EdgeColor', [0.5 0.5 0.5]);
xlabel(ax, 'y (m)'); ylabel(ax, 'x (m)'); legend(ax, 'Location', 'northoutside');
title(ax, 'TCP path seen from above');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
for k = 1:2
    r = PA.(ctrls{k});
    plot(ax, r.t, 1000*r.eTool, 'Color', colors(k,:), 'DisplayName', upper(ctrls{k}));
end
set(ax, 'YScale', 'log'); ylim(ax, [1e-3 Inf]);
xlabel(ax, 't (s)'); ylabel(ax, 'tool position error (mm)');
legend(ax, 'Location', 'northoutside'); title(ax, 'Tracking error while painting');
exportgraphics(fig, fullfile(outDir, 'paint_path.png'), 'Resolution', 150);
close(fig);
fprintf('Results and plots saved in %s\n', outDir);
