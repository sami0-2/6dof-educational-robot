%VERIFY_DYNAMICS  Check the rigid-body dynamics of robot_dyn.m against Simscape.
%
%   Check 0: the CAD masses in Assem1_DataFile.m add up to cfg.massRef
%            (see scale_smidata_mass; a re-export brings back 1000 kg/m^3).
%   Check 1: each CAD part must stay rigidly attached to its DH link frame
%            for random joint angles (validates the part <-> link mapping).
%   Check 2: drives Assem1.slx along a smooth trajectory that moves all six
%            joints, measures each joint's computed torque, and compares it
%            with robot.rne(q, qd, qdd) evaluated at the measured motion.
%            (Joint sensing and temporary To Workspace blocks are added; the
%            model is closed without saving, also if a check errors.)
%   Check 3: the controller's own dynamics, rne_dh.m (no toolbox objects),
%            must equal robot.rne, including reflected rotor inertia.
%
%   Prints PASS, or ends with an error on FAIL.
%
%   Run from this folder:  verify_dynamics
%
%   See also ROBOT_DYN, VERIFY_DH.

clear; clc;
[robot, cfg, dyn] = robot_dyn();
Assem1_DataFile;                       % defines smiData

fprintf('Link masses [kg]: %s  (total moving %.2f kg)\n', num2str(dyn.mass, '%7.3f'), sum(dyn.mass));

%% Check 0 - CAD masses scaled to the reference weight (lost on a re-export)
massTotal = sum([smiData.Solid.mass]);
massOk = abs(massTotal - cfg.massRef) < 1e-6 * cfg.massRef;
fprintf('Check 0: total CAD mass %.3f kg, target cfg.massRef %.3f kg\n', massTotal, cfg.massRef);
if ~massOk
    error('verify_dynamics:mass', ['FAIL: smiData masses do not add up to cfg.massRef. ' ...
          'After a re-export run scale_smidata_mass, then this script again.']);
end

%% Check 1 - parts rigidly attached to their DH link frames
rng(2);
Q = (rand(50,6) - 0.5) * 2*pi;
T_ref = []; drift = 0;
for n = 1:size(Q,1)
    q = Q(n,:);
    Tp = sm_part_poses(smiData, cfg.toSim(q));
    Tl = zeros(4,4,6);
    for i = 1:6
        T_link = cfg.T_world_base * SerialLink(robot.links(1:i)).fkine(q(1:i)).T;
        Tl(:,:,i) = T_link \ Tp(:,:,i+1);
    end
    if isempty(T_ref), T_ref = Tl; end
    drift = max(drift, max(abs(Tl(:) - T_ref(:))));
end
fprintf('Check 1 (%d poses): max part-to-link drift %.2e\n', size(Q,1), drift);

%% Check 2 - joint torques: Simscape vs robot.rne
% Rest -> pose A -> pose B -> rest, quintic segments, every joint moving.
qA = [ 0.8  0.6 -0.9  1.0  0.7 -1.2];
qB = [-0.6  0.9  0.5 -0.8 -0.6  0.9];
seg = 0.8;                             % s per segment
dt  = 1e-3;
n   = round(seg/dt) + 1;
s1 = jtraj(zeros(1,6), qA, n); s2 = jtraj(qA, qB, n); s3 = jtraj(qB, zeros(1,6), n);
q_all = [s1; s2(2:end,:); s3(2:end,:)];
t     = (0:size(q_all,1)-1)' * dt;
tEnd  = t(end) + 0.2;

mdl = 'Assem1';
load_system(mdl);
try
    sig = {'q', 'w', 'a', 't'};        % joint sensing ports R2..R5 in this order
    for j = 1:6
        blk = [mdl '/' cfg.simscapeBlocks{j}];
        set_param(blk, 'SensePosition', 'on', 'SenseVelocity', 'on', ...
                       'SenseAcceleration', 'on', 'SenseTorqueForce', 'on');
        ph = get_param(blk, 'PortHandles');
        for k = 1:4
            name = sprintf('vd_%s%d', sig{k}, j);
            y = 60*(4*(j-1) + k);
            add_block('nesl_utility/PS-Simulink Converter', [mdl '/c_' name], 'Position', [1200 y 1240 y+30]);
            add_block('simulink/Sinks/To Workspace', [mdl '/w_' name], 'VariableName', name, ...
                      'SaveFormat', 'Array', 'Position', [1300 y 1360 y+30]);
            pc = get_param([mdl '/c_' name], 'PortHandles');
            add_line(mdl, ph.RConn(k+1), pc.LConn(1));
            add_line(mdl, ['c_' name '/1'], ['w_' name '/1']);
        end
    end
    assignin('base', 'smiData', smiData);
    assignin('base', 'q_traj', timeseries(cfg.toSim(q_all), t));
    out = sim(mdl, 'StopTime', num2str(tEnd), 'SrcWorkspace', 'base', ...
              'RelTol', '1e-6', 'MaxStep', '1e-3');
catch err
    close_system(mdl, 0);
    rethrow(err);
end
close_system(mdl, 0);                  % discard sensing changes and temporary blocks

qS = zeros(numel(out.vd_q1), 6); qdS = qS; qddS = qS; tauS = qS;
for j = 1:6
    qS(:,j)   = out.(sprintf('vd_q%d', j));
    qdS(:,j)  = out.(sprintf('vd_w%d', j));
    qddS(:,j) = out.(sprintf('vd_a%d', j));
    tauS(:,j) = out.(sprintf('vd_t%d', j));
end
qS = cfg.fromSim(qS);                  % Simscape -> DH joint angles
tauR = robot.rne(qS, qdS, qddS);

err  = abs(tauS - tauR);
peak = max(abs(tauS));
fprintf('Check 2 (%d samples):\n', size(tauS,1));
fprintf('  %-13s %10s %10s %10s\n', 'joint', 'peak N*m', 'max err', 'rel err');
for j = 1:6
    fprintf('  %-13s %10.3f %10.2e %10.2e\n', cfg.jointNames{j}, peak(j), max(err(:,j)), max(err(:,j)) / max(peak(j), eps));
end
relErr = max(max(err) ./ max(peak, 1e-3));

%% Check 3 - controller dynamics rne_dh.m vs the toolbox
% Rigid body plus reflected rotor inertia (RTB adds G^2*Jm*qdd).
act = actuator_params();
P   = dyn_params(robot, act);
P.B = zeros(1,6); P.Tc = zeros(1,6);   % friction models differ; compared separately below
for j = 1:6
    robot.links(j).Jm = act.Jm(j); robot.links(j).G = act.G(j);
end
rng(4);
Qr = (rand(200, 18) - 0.5) * 2*pi;
rneErr = 0;
for k = 1:size(Qr,1)
    a = Qr(k,1:6); b = Qr(k,7:12); c = Qr(k,13:18);
    rneErr = max(rneErr, max(abs(rne_dh(a, b, c, P)' - robot.rne(a, b, c))));
end
% Friction must add exactly B*qd + Tc*tanh(qd/wTc) on top of the rigid-body torque.
Pf = P; Pf.B = act.B; Pf.Tc = act.Tc;
qdT = [2 -1 0.5 -0.3 0.004 -3];
fricErr = max(abs(rne_dh(zeros(1,6), qdT, zeros(1,6), Pf)' - rne_dh(zeros(1,6), qdT, zeros(1,6), P)' ...
                  - (act.B .* qdT + act.Tc .* tanh(qdT / P.wTc))));
fprintf('Check 3 (200 random states): rne_dh vs robot.rne max error %.2e N*m, friction %.2e N*m\n', ...
        rneErr, fricErr);

if drift < 1e-9 && relErr < 1e-3 && rneErr < 1e-9 && fricErr < 1e-12
    disp('PASS: robot_dyn dynamics match the Simscape model.');
else
    error('verify_dynamics:fail', 'FAIL: robot_dyn dynamics and Simscape model disagree.');
end
