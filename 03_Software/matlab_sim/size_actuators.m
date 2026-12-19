%SIZE_ACTUATORS  Check that each joint's motor + gearbox can deliver the torque it needs.
%
%   1. Static check: worst-case gravity torque over 20,000 random poses,
%      with the design payload (actuator_params) at the flange.
%   2. Dynamic check: torque needed along the reference trajectories
%      ('waypoints', 'fast'), including rotor inertia and friction, compared
%      with what the motor can give AT THAT SPEED (stepper torque falls with
%      speed, see motor_torque_limit.m).
%
%   3. Speed check against the reference robot (NEURA MAiRA max joint speeds,
%      cfg.qdMaxRef in robot_dh): can each joint run at that speed while
%      holding its worst-case gravity torque? Constant speed, so no
%      acceleration torque; a target, not a pass/fail requirement.
%
%   Load ratio = needed torque / available torque. Below 1 the motor can do
%   it; below 0.8 leaves the usual 20 % safety margin.
%   Saves a torque-speed plot per joint to 05_Media/controller/.
%
%   Run from this folder:  size_actuators
%
%   See also ACTUATOR_PARAMS, MOTOR_TORQUE_LIMIT, RNE_DH.

clear; clc;
[robot, cfg] = robot_dyn();
act = actuator_params();
P   = dyn_params(robot, act, act.payloadMass, act.payloadOffset);
avail = @(qd) act.G .* act.eta .* ...
        motor_torque_limit(act.G .* qd, act.Tpull0, act.wCorner, act.wMax);  % joint side

%% 1. Static: worst-case gravity torque (random poses within the joint limits)
rng(3);
Qs = cfg.qlim(:,1)' + rand(20000, 6) .* diff(cfg.qlim, 1, 2)';
gMax = zeros(1,6);
for k = 1:size(Qs,1)
    gMax = max(gMax, abs(rne_dh(Qs(k,:), zeros(1,6), zeros(1,6), P))');
end
staticAvail = act.G .* act.eta .* act.Tpull0;

%% 2. Dynamic: along the reference trajectories
trajNames = {'waypoints', 'fast'};
res = struct();
for k = 1:numel(trajNames)
    ref = ref_trajectory(trajNames{k});
    N = numel(ref.t);
    tau = zeros(N, 6); lim = zeros(N, 6);
    for i = 1:N
        tau(i,:) = rne_dh(ref.q(i,:), ref.qd(i,:), ref.qdd(i,:), P)';
        lim(i,:) = avail(ref.qd(i,:));
    end
    res.(trajNames{k}).tau = tau;
    res.(trajNames{k}).qd  = ref.qd;
    res.(trajNames{k}).load = max(abs(tau) ./ max(lim, 1e-9));
    res.(trajNames{k}).wMotorPeak = max(abs(ref.qd)) .* act.G;
end

%% 3. Speed: MAiRA joint speeds while holding the worst gravity torque
wNoLoad = act.wMax ./ act.G;                     % joint speed where motor torque reaches 0
availTgt = avail(cfg.qdMaxRef);                  % joint-side torque at the target speed
speedLoad = gMax ./ max(availTgt, 1e-9);
wHold = zeros(1,6);                              % top speed that still holds gMax
for j = 1:6
    wj = linspace(0, wNoLoad(j), 4000);
    capJ = act.G(j) * act.eta(j) * motor_torque_limit(act.G(j)*wj, act.Tpull0(j), act.wCorner(j), act.wMax(j));
    wHold(j) = max([0, wj(capJ >= gMax(j))]);
end

%% Report
fprintf('Payload for sizing: %.2f kg, %.0f mm past the flange\n\n', act.payloadMass, 1000*act.payloadOffset);
fprintf('%-13s %-19s %5s | %9s %9s %6s | %6s %6s\n', 'joint', 'motor', 'G', ...
        'g max', 'stall cap', 'static', 'wayp.', 'fast');
fprintf('%-13s %-19s %5s | %9s %9s %6s | %6s %6s\n', '', '', '', 'N*m', 'N*m', 'load', 'load', 'load');
for j = 1:6
    fprintf('%-13s %-19s %5d | %9.2f %9.2f %6.2f | %6.2f %6.2f\n', cfg.jointNames{j}, act.motorName(j), ...
            act.G(j), gMax(j), staticAvail(j), gMax(j)/staticAvail(j), ...
            res.waypoints.load(j), res.fast.load(j));
end
fprintf('\nPeak motor speed (rad/s): waypoints [%s], fast [%s]; limit wMax [%s]\n', ...
        num2str(res.waypoints.wMotorPeak, '%5.0f'), num2str(res.fast.wMotorPeak, '%5.0f'), ...
        num2str(act.wMax, '%5.0f'));

worst = max([gMax ./ staticAvail; res.waypoints.load; res.fast.load]);
if all(worst < 0.8)
    disp('PASS: every joint has at least 20 % torque margin.');
elseif all(worst < 1)
    disp('MARGINAL: every joint can do it, but some have less than 20 % margin.');
else
    fprintf('OVERLOAD on: %s\n', strjoin(cfg.jointNames(worst >= 1), ', '));
end

fprintf('\nSpeed vs. reference robot (NEURA MAiRA), holding the worst static torque:\n');
fprintf('%-13s %8s %8s %9s %9s %6s %9s\n', 'joint', 'target', 'no-load', 'T avail', 'g max', 'load', 'holds g');
fprintf('%-13s %8s %8s %9s %9s %6s %9s\n', '', 'deg/s', 'deg/s', 'N*m', 'N*m', '', 'deg/s');
for j = 1:6
    fprintf('%-13s %8.0f %8.0f %9.2f %9.2f %6.2f %9.0f\n', cfg.jointNames{j}, rad2deg(cfg.qdMaxRef(j)), ...
            rad2deg(wNoLoad(j)), availTgt(j), gMax(j), speedLoad(j), rad2deg(wHold(j)));
end
slow = wHold < cfg.qdMaxRef;
if any(slow)
    fprintf('Below the MAiRA speed on: %s\n', strjoin(cfg.jointNames(slow), ', '));
else
    disp('Every joint reaches the MAiRA speed while holding its worst gravity torque.');
end

%% Plot: torque-speed curve and operating points per joint
outDir = fullfile('..', '..', '05_Media', 'controller');
if ~exist(outDir, 'dir'), mkdir(outDir); end
fig = figure('Visible', 'off', 'Position', [100 100 1200 700]);
tl = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact');
for j = 1:6
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    wj = linspace(0, max(wNoLoad(j), 1.1*cfg.qdMaxRef(j)), 400);
    capJ = act.G(j) * act.eta(j) * motor_torque_limit(act.G(j)*wj, act.Tpull0(j), act.wCorner(j), act.wMax(j));
    plot(ax, wj, capJ, 'k-', 'LineWidth', 1.5, 'DisplayName', 'available');
    plot(ax, abs(res.waypoints.qd(:,j)), abs(res.waypoints.tau(:,j)), '.', 'MarkerSize', 3, 'DisplayName', 'waypoints');
    plot(ax, abs(res.fast.qd(:,j)), abs(res.fast.tau(:,j)), '.', 'MarkerSize', 3, 'DisplayName', 'fast');
    yline(ax, gMax(j), ':', 'DisplayName', 'worst static');
    xline(ax, cfg.qdMaxRef(j), 'r--', 'DisplayName', 'MAiRA speed');
    title(ax, sprintf('J%d %s (G = %d)', j, cfg.jointNames{j}, act.G(j)));
    xlabel(ax, 'joint speed |qd| (rad/s)'); ylabel(ax, 'joint torque (N\cdotm)');
    if j == 1, legend(ax, 'Location', 'northeast'); end
end
title(tl, 'Actuator sizing: needed torque vs. available stepper torque');
exportgraphics(fig, fullfile(outDir, 'actuator_sizing.png'), 'Resolution', 150);
close(fig);
fprintf('Plot saved: %s\n', fullfile(outDir, 'actuator_sizing.png'));
