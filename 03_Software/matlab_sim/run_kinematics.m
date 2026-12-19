%RUN_KINEMATICS  IK and Jacobian for one target pose, then show it in Simscape.
%
%   Solves IK for a single tool pose, reports the joint angles, the geometric
%   Jacobian and how close the pose is to a singularity, then holds the arm
%   at that pose in Assem1.slx.
%
%   Run from this folder:  run_kinematics
%
%   See also ROBOT_DH, IK_ROBUST.

clear; clc;

%% 1. Robot model
[robot, cfg] = robot_dh();             % q = 0 is the CAD pose: arm straight up

%% 2. Inverse kinematics
% Target: position in metres (DH base frame, z up); tool rotated 90 deg
% about y, so the tool z axis points along +x.
T_target = transl(0.50, 0.20, 0.60) * tr_rot('y', pi/2);

q_seed = [0, pi/6, pi/3, 0, pi/6, 0];
q_cmd  = ik_robust(robot, T_target, q_seed);

fprintf('Joint angles q_cmd: [%s] rad\n', num2str(q_cmd, '%9.4f'));
fprintf('                    [%s] deg\n', num2str(rad2deg(q_cmd), '%9.2f'));
fprintf('Position error    : %.1e m\n', norm(robot.fkine(q_cmd).t - T_target(1:3,4)));

%% 3. Geometric Jacobian in the base frame
% Rows 1-3: linear velocity (vx, vy, vz); rows 4-6: angular velocity (wx, wy, wz).
J = robot.jacob0(q_cmd);
disp('Geometric Jacobian J (base frame):');
disp(J);

% Singularity check: det(J) -> 0 and cond(J) -> inf near a singular pose.
fprintf('det(J)  = %.4g\n', det(J));
fprintf('cond(J) = %.4g\n', cond(J));

%% 4. Simulate: hold q_cmd for 2 s (DH angles -> Simscape joint angles)
q_traj = timeseries(repmat(cfg.toSim(q_cmd), 2, 1), [0; 2]);
sim('Assem1', 'StopTime', '2');
