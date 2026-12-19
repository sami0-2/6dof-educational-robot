%VERIFY_DH  Check robot_dh.m against the Simscape model of the arm.
%
%   Check 1: rebuilds the Simscape joint chain from smiData (the frames
%            exported from SolidWorks) and compares tool pose with
%            robot.fkine for random joint angles.
%   Check 2: runs Assem1.slx at a few constant poses and compares the
%            Transform Sensor reading with the DH prediction.
%            (Temporary To Workspace blocks are added; the model is
%            closed without saving, also if a check errors.)
%
%   Prints PASS, or ends with an error on FAIL (non-zero exit code under
%   matlab -batch).
%
%   Run from this folder:  verify_dh
%
%   See also ROBOT_DH.

clear; clc;
[robot, cfg] = robot_dh();
Assem1_DataFile;                       % defines smiData

%% Check 1 - kinematic chain from smiData
jointIDs = {'Base-1:-:Base_joint-1', 'Base_joint-1:-:Shoulder-1', ...
            'Shoulder-1:-:Elbow-2',  'Elbow-2:-:Wrist_roll-1', ...
            'Wrist_roll-1:-:Wrist_yaw-1', 'Wrist_yaw-1:-:Wrist_pitch-1'};

% Home offsets must agree with the CAD joint positions in smiData
smiHome = zeros(1,6);
for i = 1:6
    k = strcmp([smiData.RevoluteJoint.ID], "[" + jointIDs{i} + "]");
    smiHome(i) = deg2rad(smiData.RevoluteJoint(k).Rz.Pos);
end
fprintf('Home offset mismatch vs smiData: %.2e rad\n', max(abs(smiHome - cfg.qSimHome)));

rng(1);
N = 200;
Q = (rand(N,6) - 0.5) * 2*pi;          % random poses, +/-180 deg
Q(1,:) = 0;                            % include the home pose
posErr = zeros(N,1); Rconst = [];
rotErr = zeros(N,1);
for n = 1:N
    q = Q(n,:);
    T_dh = cfg.T_world_base * robot.fkine(q).T;            % tool in World
    T_wp = sm_chain(smiData, jointIDs, cfg.toSim(q));      % Wrist_pitch origin in World
    T_sm = T_wp * [eye(3) [0; 0.05; 0]; 0 0 0 1];          % flange face (part +Y)
    posErr(n) = norm(T_dh(1:3,4) - T_sm(1:3,4));
    R = T_sm(1:3,1:3)' * T_dh(1:3,1:3);                    % must be constant
    if isempty(Rconst), Rconst = R; end
    rotErr(n) = norm(R - Rconst, 'fro');
end
fprintf('Check 1 (%d poses): max position error %.2e m, max orientation drift %.2e\n', ...
        N, max(posErr), max(rotErr));
disp('  Constant rotation Wrist_pitch part frame -> DH tool frame:'); disp(round(Rconst, 6));

%% Check 2 - run the Simulink model
mdl = 'Assem1';
testQ = [zeros(1,6);
         0.3 0.4 0.6 0.5 -0.7 0.2;
        -1.0 -0.5 1.2 -0.8 0.9 1.5;
         2.0 0.8 -0.4 1.1 0.5 -1.0];
simErr = zeros(size(testQ,1),1);

load_system(mdl);
try
    conv  = sprintf('PS-Simulink\nConverter');
    names = {'px', 'py', 'pz'};
    srcs  = {conv, [conv '1'], [conv '2']};
    for i = 1:3
        blk = [mdl '/verify_' names{i}];
        add_block('simulink/Sinks/To Workspace', blk, 'VariableName', names{i}, ...
                  'SaveFormat', 'Array', 'Position', [900 100*i 960 100*i+30]);
        add_line(mdl, [srcs{i} '/1'], ['verify_' names{i} '/1'], 'autorouting', 'on');
    end
    assignin('base', 'smiData', smiData);
    for n = 1:size(testQ,1)
        q = testQ(n,:);
        % From Workspace reads q_traj from the base workspace.
        assignin('base', 'q_traj', timeseries(repmat(cfg.toSim(q), 2, 1), [0; 1]));
        out = sim(mdl, 'StopTime', '0.5', 'SrcWorkspace', 'base');
        p_sim = [out.px(end); out.py(end); out.pz(end)];
        T_pred = cfg.T_world_base * robot.fkine(q).T * cfg.T_tool_sensor;
        simErr(n) = norm(p_sim - T_pred(1:3,4));
        fprintf('  pose %d: sensor [%7.4f %7.4f %7.4f]  DH [%7.4f %7.4f %7.4f]  err %.1e m\n', ...
                n, p_sim, T_pred(1:3,4), simErr(n));
    end
catch err
    close_system(mdl, 0);              % discard the temporary blocks
    rethrow(err);
end
close_system(mdl, 0);                  % discard the temporary blocks
fprintf('Check 2 (%d simulated poses): max position error %.2e m\n', numel(simErr), max(simErr));

if max(posErr) < 1e-9 && max(rotErr) < 1e-9 && max(simErr) < 1e-4
    disp('PASS: DH model matches the Simscape model.');
else
    error('verify_dh:fail', 'FAIL: DH model and Simscape model disagree.');
end

%% ---------------------------------------------------------------------
function T = sm_chain(smiData, jointIDs, qSim)
% World pose of the Wrist_pitch part, following the Simscape joints:
% T_follower = T_base * B * Rz(q) * inv(F)
T = rigid(smiData, "RootGround[Base-1]");
for i = 1:6
    B = rigid(smiData, "B[" + jointIDs{i} + "]");
    F = rigid(smiData, "F[" + jointIDs{i} + "]");
    c = cos(qSim(i)); s = sin(qSim(i));
    Rz = [c -s 0 0; s c 0 0; 0 0 1 0; 0 0 0 1];
    T = T * B * Rz / F;
end
end

function T = rigid(smiData, id)
k = strcmp([smiData.RigidTransform.ID], id);
rt = smiData.RigidTransform(k);
a = rt.axis(:); th = rt.angle;
if norm(a) < eps || abs(th) < eps
    R = eye(3);
else
    a = a / norm(a);
    K = [0 -a(3) a(2); a(3) 0 -a(1); -a(2) a(1) 0];
    R = eye(3) + sin(th)*K + (1 - cos(th))*K*K;
end
T = [R rt.translation(:)/1000; 0 0 0 1];   % mm -> m
end
