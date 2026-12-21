%EXPORT_WEB_PARAMS  Write the dynamics, drives, controller and work cell for the web simulator.
%
%   export_web_params
%
%   Writes ../web_sim/data/eduarm_params.json, which the browser simulator
%   (03_Software/web_sim) loads to run the same closed loop as arm_control.slx:
%     dyn      link masses, centres of mass and inertias in the DH link frames
%              (robot_dyn), gravity
%     act      actuator_params (gear ratio, efficiency, pull-out curve, rotor
%              inertia, friction, encoder resolution)
%     ctrl     control_params timing and the inertia range Jmin/Jmax that sets
%              the PID gains (so the page can retune for any bandwidth)
%     wc       workcell (table, tool, cube, canvas, spray, contact, gripper)
%     check    reference numbers for web_sim/check.html: rne_dh torques of the
%              controller models, gains at 4 Hz, the planned task references
%              (plan_task, all three tasks) at sample times, and the MATLAB
%              task results (05_Media/tasks/task_results.csv, hanoi_results.csv)
%              to compare the browser runs with.
%
%   Re-run it after any change to robot_dh, the mass scaling, actuator_params,
%   control_params, workcell or the task definitions, then open check.html.
%
%   Run from this folder:  matlab -batch "export_web_params"
%
%   See also ROBOT_DYN, ACTUATOR_PARAMS, CONTROL_PARAMS, WORKCELL, PLAN_TASK.

clear; clc;
outFile = fullfile('..', 'web_sim', 'data', 'eduarm_params.json');

%% 1. Model data
[robot, cfg] = robot_dyn();
act = actuator_params();
W   = workcell();
Cp  = control_params('pid');
Cc  = control_params('ctc');

D.dyn.m = [robot.links.m];
D.dyn.r = cell(1, 6);  D.dyn.I = cell(1, 6);
for i = 1:6
    D.dyn.r{i} = robot.links(i).r(:)';
    D.dyn.I{i} = robot.links(i).I;
end
D.dyn.g = robot.gravity(:)';
D.dyn.qlim = cfg.qlim;

D.act = rmfield(act, 'motorName');
D.act.motorName = cellstr(act.motorName);
D.act.wTc = 0.01;                      % rad/s, friction breakaway speed in the plant

D.ctrl.Ts = Cp.Ts;  D.ctrl.fcVel = Cp.fcVel;  D.ctrl.alphaV = Cp.alphaV;
D.ctrl.wTc = Cp.wTc;  D.ctrl.Jmin = Cp.J(1,:);  D.ctrl.Jmax = Cp.J(2,:);
D.ctrl.uMax = Cp.uMax;
D.wc = W;

%% 2. Reference numbers for check.html
rng(7);
n = 10;
Q = (rand(n, 6) - 0.5) * 2;  Qd = (rand(n, 6) - 0.5) * 2;  Qdd = (rand(n, 6) - 0.5) * 4;
D.check.q = Q;  D.check.qd = Qd;  D.check.qdd = Qdd;
D.check.tauP = zeros(n, 6);  D.check.tauPobj = zeros(n, 6);
for k = 1:n
    D.check.tauP(k,:)    = rne_dh(Q(k,:), Qd(k,:), Qdd(k,:), Cc.P)';
    D.check.tauPobj(k,:) = rne_dh(Q(k,:), Qd(k,:), Qdd(k,:), Cc.Pobj)';
end
D.check.gains.pid = struct('Kp', Cp.Kp, 'Kd', Cp.Kd, 'Ki', Cp.Ki);
D.check.gains.ctc = struct('Kp', Cc.Kp, 'Kd', Cc.Kd, 'Ki', Cc.Ki);

tasks = {'pick_place', @task_pick_place; 'paint', @task_paint; 'hanoi', @task_hanoi};
for k = 1:size(tasks, 1)
    ref = tasks{k,2}();
    idx = unique(round(linspace(1, numel(ref.t), 200)));
    D.check.plan.(tasks{k,1}) = struct('tEnd', ref.t(end), 't', ref.t(idx), ...
        'q', ref.q(idx,:), 'qd', ref.qd(idx,:), 'grip', ref.grip(idx), 'spray', ref.spray(idx), ...
        'held', ref.held(idx));
end

% Results of run_tasks and run_hanoi: one list of rows (their columns differ)
D.check.results = {};
for f = {'task_results.csv', 'hanoi_results.csv'}
    csv = fullfile('..', '..', '05_Media', 'tasks', f{1});
    if isfile(csv)
        D.check.results = [D.check.results; num2cell(table2struct(readtable(csv)))];
    end
end

%% 3. Write
if ~exist(fileparts(outFile), 'dir'), mkdir(fileparts(outFile)); end
txt = jsonencode(D, 'PrettyPrint', true);
fid = fopen(outFile, 'w');
fwrite(fid, txt, 'char');
fclose(fid);
fprintf('Wrote %s (%.0f kB)\n', outFile, numel(txt) / 1024);
