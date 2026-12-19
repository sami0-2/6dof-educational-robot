%TEST  Move through four overhead waypoints and play the motion in Simscape.
%
%   Solves IK for four tool poses, joins them with quintic joint-space
%   trajectories (closed loop back to the first waypoint), and runs Assem1.slx.
%
%   Run from this folder:  test
%
%   See also ROBOT_DH, IK_ROBUST, JTRAJ.

clear; clc;

%% 1. Robot model
[robot, cfg] = robot_dh();             % q = 0 is the CAD pose: arm straight up

%% 2. Waypoints (DH base frame: metres, z up)
T1 = transl( 0.55, -0.60, 0.90) * tr_rot('y', pi/4);   % high, left
T2 = transl( 0.35,  0.00, 1.25) * tr_rot('y', 0);      % top, centre
T3 = transl( 0.55,  0.60, 0.90) * tr_rot('y', pi/4);   % high, right
T4 = transl( 0.75,  0.00, 1.05) * tr_rot('y', pi/3);   % high, front

%% 3. Inverse kinematics
% Seed: shoulder and elbow leaning forward (+x), wrist bent, elbow up.
% Each waypoint is seeded with the previous solution so the arm stays on
% one IK branch.
q_seed = [0, pi/6, pi/3, 0, pi/6, 0];
q1 = ik_robust(robot, T1, q_seed);
q2 = ik_robust(robot, T2, q1);
q3 = ik_robust(robot, T3, q2);
q4 = ik_robust(robot, T4, q3);

Q  = [q1; q2; q3; q4];
Tw = {T1, T2, T3, T4};
for k = 1:4
    e = norm(robot.fkine(Q(k,:)).t - Tw{k}(1:3,4));
    fprintf('Waypoint %d: q = [%s] deg, position error %.1e m\n', k, ...
            num2str(rad2deg(Q(k,:)), '%7.1f'), e);
end

%% 4. Joint trajectory (8 s, closed loop)
t_total       = 8;                     % s
steps_per_seg = 100;
seg1 = jtraj(q1, q2, steps_per_seg);
seg2 = jtraj(q2, q3, steps_per_seg);
seg3 = jtraj(q3, q4, steps_per_seg);
seg4 = jtraj(q4, q1, steps_per_seg);

% Drop each segment's first sample: it repeats the previous segment's end.
q_all = [seg1; seg2(2:end,:); seg3(2:end,:); seg4(2:end,:)];
t     = linspace(0, t_total, size(q_all,1))';

%% 5. Simulate (DH angles -> Simscape joint angles)
q_traj = timeseries(cfg.toSim(q_all), t);
sim('Assem1', 'StopTime', num2str(t_total));
