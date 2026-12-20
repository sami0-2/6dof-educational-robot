%CIRCLE_DOWN  Tool points straight down just outside the base, then the
%   base (J1) turns one full circle so the tool sweeps a circle around it.
%
%   Sequence: home (arm up) -> above target -> straight down to target
%             -> J1 turns 360 deg -> straight up -> home
%
%   Edit the parameters in section 1. Positions are in the DH base frame:
%   metres, origin at the centre of the base's floor face, z up.
%
%   Run from this folder:  circle_down
%
%   See also ROBOT_DH, IK_ROBUST, CTRAJ, TPOLY.

clear; clc;

%% 1. Parameters
baseRadius = 0.126;   % Base cylinder radius (from CAD), m
gap        = 0.22;    % How far outside the base edge the tool tip sits, m. Below ~0.16 the
                      % elbow would fold past its 150 deg limit (cfg.qlim); 0.22 leaves q3 = 143 deg
toolHeight = 0.10;    % Tool tip height above the floor, m (base top is at 0.10)
liftHeight = 0.15;    % Approach/retract height above the target, m

tApproach = 3;        % s, home -> above target
tDescend  = 1.5;      % s, above target -> target
tCircle   = 8;        % s, one full base revolution
tRetract  = 1.5;      % s, target -> above target
tReturn   = 3;        % s, above target -> home
dt        = 0.01;     % s, trajectory sample time

%% 2. Robot model
[robot, cfg] = robot_dh();             % q = 0 is the CAD pose: arm straight up

r       = baseRadius + gap;            % circle radius
Tdown   = tr_rot('x', pi);             % tool z axis pointing straight down
T_above = transl(r, 0, toolHeight + liftHeight) * Tdown;

%% 3. Inverse kinematics (numerical, multi-start)
% Preferred posture: base facing the target, upper arm leaning back, elbow
% up and folded so the forearm comes down in front of the base, wrist bent
% so the tool points down. J5's axis is opposite to J2/J3, so
% q2 + q3 - q5 = 180 deg.
q_seed  = [0, -0.5, 2.7, 0, -0.9, 0];
q_above = ik_robust(robot, T_above, q_seed);

% The flange spin (J6) about the vertical tool axis is free. Pick the tool's
% yaw so that J6 = 0 here, avoiding a needless flange rotation on approach.
Tdown   = Tdown * tr_rot('z', -q_above(6));
T_tgt   = transl(r, 0, toolHeight) * Tdown;
T_above = transl(r, 0, toolHeight + liftHeight) * Tdown;
q_above(6) = 0;
q_tgt   = ik_robust(robot, T_tgt, q_above);

%% 4. Build the joint trajectory
n = @(T) max(2, round(T/dt) + 1);      % samples in a segment of duration T

% a) home -> above target (smooth joint-space move)
seg1 = jtraj(zeros(1,6), q_above, n(tApproach));

% b) straight-line descent in Cartesian space
seg2 = cartesian_segment(robot, T_above, T_tgt, q_above, n(tDescend));

% c) base revolution: only J1 moves, smooth start/stop (quintic profile)
s    = tpoly(0, 2*pi, n(tCircle));
seg3 = repmat(seg2(end,:), numel(s), 1);
seg3(:,1) = seg2(end,1) + s;

% d) straight-line retract, then e) return home
q_endCircle = seg3(end,:);
T_endAbove  = robot.fkine(q_endCircle).T * transl(0, 0, -liftHeight);  % tool z points down
seg4 = cartesian_segment(robot, robot.fkine(q_endCircle).T, T_endAbove, q_endCircle, n(tRetract));
% Unwind J1 on the way home (it is at +360 deg after the circle)
seg5 = jtraj(seg4(end,:), zeros(1,6), n(tReturn));

% Concatenate, dropping each segment's first sample (it repeats the previous end)
q_all = [seg1; seg2(2:end,:); seg3(2:end,:); seg4(2:end,:); seg5(2:end,:)];
t     = (0:size(q_all,1)-1)' * dt;
t_total = t(end);

%% 5. Check the result
circ = seg3;
P = zeros(size(circ,1), 3); tilt = zeros(size(circ,1), 1);
for k = 1:size(circ,1)
    T = robot.fkine(circ(k,:)).T;
    P(k,:)  = T(1:3,4)';
    tilt(k) = acosd(-T(3,3));          % angle between tool z and straight down
end
radius = hypot(P(:,1), P(:,2));
fprintf('Circle radius  : %.3f m (target %.3f), deviation %.1e m\n', mean(radius), r, max(abs(radius - r)));
fprintf('Tool height    : %.3f m (target %.3f)\n', mean(P(:,3)), toolHeight);
fprintf('Tool tilt      : max %.2e deg from vertical\n', max(tilt));
fprintf('Pose at target : q = [%s] deg\n', num2str(rad2deg(q_tgt), '%7.1f'));

% Elbow fold: angle between upper arm and forearm (180 = straight)
fold = 180 - rad2deg(abs(mod(q_tgt(3) + pi, 2*pi) - pi));
fprintf('Elbow angle    : %.0f deg between upper arm and forearm\n', fold);
if fold < 45
    warning(['Elbow is folded to %.0f deg. The CAD links are in line with each other, ' ...
             'so on real hardware they may touch near the elbow. Increase gap to open it up.'], fold);
end
fprintf('Total duration : %.1f s, %d samples\n', t_total, numel(t));

%% 6. Play in Simscape (DH angles -> Simscape joint angles)
q_traj = timeseries(cfg.toSim(q_all), t);
sim('Assem1', 'StopTime', num2str(t_total));

%% ---------------------------------------------------------------------
function q = cartesian_segment(robot, T0, T1, qStart, N)
% Straight-line Cartesian move from T0 to T1, IK at every sample,
% each solve seeded with the previous one so the arm stays on one branch.
Ts = ctraj(T0, T1, N);
q  = zeros(N, 6);
qPrev = qStart;
for k = 1:N
    qk = ik_robust(robot, Ts(:,:,k), qPrev, 20);
    q(k,:) = qk;
    qPrev  = qk;
end
end
