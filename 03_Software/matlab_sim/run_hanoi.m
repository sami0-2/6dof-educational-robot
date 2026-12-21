%RUN_HANOI  Tower of Hanoi with three blocks, with PID and computed torque.
%
%   The task layer solves the puzzle (task_hanoi: 7 moves, stack bookkeeping,
%   straight-line tool moves), plan_task turns it into a joint reference, and
%   the closed loop (arm_control_3obj.slx: controller, stepper drives,
%   gripper, three loose blocks with table and stacking contact) carries it
%   out. Judged by:
%     - where each block ends up, against its place in the finished tower on C
%       (blocks_place_err_mm, worst block);
%     - how far a held block moved in the fingers (blocks_slip_mm);
%     - tower_solved: every block within 5 mm of its goal, i.e. the stack on
%       C is in the right order (largest at the bottom);
%   plus the usual tool error, peak torque use and saturation.
%
%   Writes 05_Media/tasks/hanoi_results.csv and the plot hanoi.png, and keeps
%   the CTC run in tempdir, where record_videos('hanoi', true) finds it.
%
%   Run from this folder:  run_hanoi      (57 s of motion
%   per controller, simulating 1 s takes about 30 s: about an hour)
%   To watch one run in Mechanics Explorer, from the MATLAB desktop:
%       r = simulate_controller('ctc', task_hanoi());
%
%   See also TASK_HANOI, RUN_TASKS, PLAN_TASK, SIMULATE_CONTROLLER.

clear; clc;
W = workcell();
outDir = fullfile('..', '..', '05_Media', 'tasks');
if ~exist(outDir, 'dir'), mkdir(outDir); end
ctrls = {'pid', 'ctc'};
colors = [0 0.447 0.741; 0.85 0.325 0.098];

%% 1. Plan and simulate
ref = task_hanoi();
nB = size(ref.objects.dims, 1);
rows = {};
for c = 1:2
    fprintf('Tower of Hanoi, %s ...\n', upper(ctrls{c}));
    r = simulate_controller(ctrls{c}, ref);
    m = hanoi_metrics(r, ref);
    r.m = m;
    R.(ctrls{c}) = r;
    if strcmp(ctrls{c}, 'ctc')              % for record_videos('hanoi', true)
        save(fullfile(tempdir, 'eduarm_video_hanoi.mat'), 'ref', 'r');
    end
    rows(end+1,:) = {'hanoi', upper(ctrls{c}), r.maxToolErrMm, max(r.peakTorqueUse), ...
        max(r.satPct), max(m.placeErrMm), max(m.slipMm), double(m.solved)}; %#ok<SAGROW>
    fprintf('  block place error %s mm, slip %s mm, solved %d\n', ...
        mat2str(m.placeErrMm, 3), mat2str(m.slipMm, 3), m.solved);
end
T = cell2table(rows, 'VariableNames', {'task', 'controller', 'max_tool_err_mm', ...
    'peak_torque_use', 'saturated_pct', 'blocks_place_err_mm', 'blocks_slip_mm', 'tower_solved'});
fprintf('\n'); disp(T);
writetable(T, fullfile(outDir, 'hanoi_results.csv'));

%% 2. Plot: block heights, tracking error, final placement
fig = figure('Visible', 'off', 'Position', [100 100 1400 480]);
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
r = R.ctc;
for k = 1:nB
    plot(ax, r.t, 1000*(r.objP(:,3,k) - W.tableZ), 'Color', ref.objects.color(k,:), 'LineWidth', 1.5, ...
         'DisplayName', sprintf('block %d (%.0f mm)', k, 1000*ref.objects.dims(k,1)));
end
xlabel(ax, 't (s)'); ylabel(ax, 'block centre above the table (mm)');
legend(ax, 'Location', 'northoutside', 'NumColumns', 3);
title(ax, 'Each block lifted and set down (CTC)');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
for c = 1:2
    plot(ax, R.(ctrls{c}).t, 1000*R.(ctrls{c}).eTool, 'Color', colors(c,:), 'DisplayName', upper(ctrls{c}));
end
yyaxis(ax, 'right'); plot(ax, ref.t, ref.grip, 'k--', 'DisplayName', 'gripper (0 open, 1 closed)');
ylabel(ax, 'gripper'); yyaxis(ax, 'left');
set(ax, 'YScale', 'log'); ylim(ax, [1e-3 Inf]);
xlabel(ax, 't (s)'); ylabel(ax, 'tool position error (mm)');
legend(ax, 'Location', 'northoutside'); title(ax, 'Tracking error');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
E = [R.pid.m.placeErrMm(:) R.ctc.m.placeErrMm(:)];
b = bar(ax, E, 'grouped');
b(1).FaceColor = colors(1,:); b(2).FaceColor = colors(2,:);
set(ax, 'XTick', 1:nB); ylim(ax, [0 Inf]);              % linear from 0: every bar shows
xlabel(ax, 'block (1 = largest)'); ylabel(ax, 'final position error (mm)');
legend(ax, {'PID', 'CTC'}, 'Location', 'northoutside');
title(ax, 'Where the blocks ended up on C');
exportgraphics(fig, fullfile(outDir, 'hanoi.png'), 'Resolution', 150);
close(fig);
fprintf('Results and plot saved in %s\n', outDir);

%% -----------------------------------------------------------------------
function m = hanoi_metrics(r, ref)
% Final block positions vs the finished tower, and slip in the fingers.
nB = size(ref.objects.dims, 1);
m.placeErrMm = zeros(1, nB);
for k = 1:nB
    m.placeErrMm(k) = 1000 * norm(r.objP(end,:,k) - ref.hanoi.goal(k,:));
end
m.solved = all(m.placeErrMm < 5);
% Slip: held block centre vs the grasp centre (graspOff below the TCP; the
% tool points down), while the fingers are fully closed.
m.slipMm = zeros(1, nB);
closed = r.grip > 0.99;
for k = 1:nB
    in = closed & round(r.held) == k;
    if any(in)
        g = r.tcpP(in,:) - [0 0 ref.objects.graspOff(k)];
        m.slipMm(k) = 1000 * max(vecnorm(r.objP(in,:,k) - g, 2, 2));
    end
end
end
