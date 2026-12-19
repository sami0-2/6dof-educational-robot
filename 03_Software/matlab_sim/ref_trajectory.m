function ref = ref_trajectory(name, dt)
%REF_TRAJECTORY  Reference joint trajectories (position, velocity, acceleration).
%
%   ref = ref_trajectory(name)        % dt = 1e-3 s
%   ref = ref_trajectory(name, dt)
%
%   name:
%     'waypoints' - the test.m route: four overhead tool poses (IK), 2 s per
%                   segment, closed loop, 8 s. Moderate speed.
%     'fast'      - rest -> pose A -> pose B -> rest, 1.2 s per segment, all
%                   six joints moving at once. Demanding; used to expose
%                   actuator limits and controller differences.
%     'hold'      - arm held still at a forward-leaning pose for 3 s
%                   (gravity disturbance only).
%
%   ref fields: name, t (Nx1 s), q, qd, qdd (Nx6, DH joint angles).
%   Every trajectory starts at rest at ref.q(1,:), which is where the
%   simulation also starts. Errors if any joint leaves cfg.qlim (robot_dh).
%
%   See also RUN_CONTROLLER, SIZE_ACTUATORS, JTRAJ.

if nargin < 2, dt = 1e-3; end

switch lower(name)
    case 'waypoints'
        [robot, ~] = robot_dh();
        T = {transl( 0.55, -0.60, 0.90) * tr_rot('y', pi/4), ...
             transl( 0.35,  0.00, 1.25) * tr_rot('y', 0), ...
             transl( 0.55,  0.60, 0.90) * tr_rot('y', pi/4), ...
             transl( 0.75,  0.00, 1.05) * tr_rot('y', pi/3)};
        Q = zeros(4, 6);
        seed = [0, pi/6, pi/3, 0, pi/6, 0];
        for k = 1:4
            Q(k,:) = ik_robust(robot, T{k}, seed);
            seed = Q(k,:);
        end
        Q = [Q; Q(1,:)];                                 % close the loop
        ref = segments(Q, 2.0, dt);
    case 'fast'
        Q = [zeros(1,6);
             0.8  0.6 -0.9  1.0  0.7 -1.2;
            -0.6  0.9  0.5 -0.8 -0.6  0.9;
             zeros(1,6)];
        ref = segments(Q, 1.2, dt);
    case 'hold'
        qh = [0 0.6 0.9 0 0.5 0];
        t = (0:dt:3)';
        ref.t = t;
        ref.q = repmat(qh, numel(t), 1);
        ref.qd = zeros(numel(t), 6);
        ref.qdd = zeros(numel(t), 6);
    otherwise
        error('ref_trajectory:name', 'Unknown trajectory "%s".', name);
end
ref.name = lower(name);

% Every reference must stay inside the joint limits (arm_control.slx has
% hard stops there).
[~, cfg] = robot_dh();
out = any(ref.q < cfg.qlim(:,1)' | ref.q > cfg.qlim(:,2)', 1);
if any(out)
    error('ref_trajectory:limits', 'Trajectory "%s" leaves the joint limits on J%s.', ...
          ref.name, num2str(find(out)));
end
end

function ref = segments(Q, Tseg, dt)
% Quintic (jtraj) segments through the rows of Q, Tseg seconds each.
ts = (0:dt:Tseg)';
q = []; qd = []; qdd = [];
for k = 1:size(Q,1)-1
    [a, b, c] = jtraj(Q(k,:), Q(k+1,:), ts);
    if k > 1                                             % drop the repeated sample
        a = a(2:end,:); b = b(2:end,:); c = c(2:end,:);
    end
    q = [q; a]; qd = [qd; b]; qdd = [qdd; c];            %#ok<AGROW>
end
ref.t = (0:size(q,1)-1)' * dt;
ref.q = q; ref.qd = qd; ref.qdd = qdd;
end
