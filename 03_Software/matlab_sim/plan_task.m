function ref = plan_task(steps, tcp0, name)
%PLAN_TASK  Turn a list of tool moves into a joint reference for the controller.
%
%   ref = plan_task(steps, tcp0, name)
%
%   The task layer of the controller. A task is a list of steps; each moves
%   the tool centre point (TCP, workcell W.tool.tcp past the flange face)
%   with the tool pointing straight DOWN, rotated by a yaw angle about z.
%   A TCP pose is written [x y z yaw] (m, m, m, rad) in the DH base frame.
%
%   tcp0  : start pose [x y z yaw]; the arm starts there at rest.
%   steps : struct array, fields
%     type    'joint' - move in joint space (quintic, smooth, path not straight)
%             'line'  - move the TCP along a straight line
%             'wait'  - stand still
%     pose    target [x y z yaw] ('joint', 'line')
%     dur     duration, s ('joint', 'wait', and 'line' with profile 'minjerk')
%     profile 'line' only: 'minjerk' (rest to rest in dur), or, for strokes at
%             constant speed: 'accel' (rest -> speed), 'const', 'decel' (-> rest)
%     speed   m/s, for 'accel' / 'const' / 'decel'
%     grip    gripper command during the step: 0 open, 1 closed
%     spray   airbrush on (1) / off (0) during the step
%     obj     (optional) which loose object the fingers close on during the
%             step (1..M, 0 = none); default 1 (the cube)
%
%   ref : as ref_trajectory (t, q, qd, qdd at 1 kHz, DH angles) plus
%     grip  (Nx1) smooth 0..1 finger command (closes/opens in W.grip.tRamp)
%     spray (Nx1) airbrush on/off
%     held  (Nx1) the step's obj (object in the fingers), stepwise
%     tcp   (Nx3) planned TCP position, m
%     stepStart (1 x numel(steps)) start time of each step, s
%
%   HOW: the TCP path is sampled at 100 Hz; each sample is solved for the
%   joint angles (Newton iterations seeded by the previous sample, so the arm
%   stays on one posture branch); a clamped cubic spline through those
%   samples gives q, qd and qdd at 1 kHz with continuous acceleration, which
%   computed-torque control needs as feedforward.
%
%   See also TASK_PICK_PLACE, TASK_PAINT, WORKCELL, IK_ROBUST.

[robot, cfg] = robot_dh();
W = workcell();
dtc = 0.01;                            % s, path sampling for IK
dt  = 1e-3;                            % s, controller rate
T6tcp = transl(0, 0, W.tool.tcp);      % flange frame -> TCP

% Tool-down TCP pose -> flange pose (what the DH model's IK solves for)
flangeOf = @(p) transl(p(1), p(2), p(3)) * tr_rot('z', p(4)) * tr_rot('x', pi) / T6tcp;

%% 1. Step timing and per-step motion functions
nS = numel(steps);
dur = zeros(1, nS);
pStart = zeros(nS, 4);
p = tcp0(:)';
for i = 1:nS
    s = steps(i);
    pStart(i,:) = p;
    switch s.type
        case 'wait'
            dur(i) = s.dur;
        case 'joint'
            dur(i) = s.dur;  p = s.pose(:)';
        case 'line'
            L = norm(s.pose(1:3) - p(1:3));
            switch s.profile
                case 'minjerk', dur(i) = s.dur;
                case {'accel', 'decel'}, dur(i) = 2*L / s.speed;
                case 'const', dur(i) = L / s.speed;
                otherwise, error('plan_task:profile', 'Unknown profile "%s".', s.profile);
            end
            p = s.pose(:)';
        otherwise
            error('plan_task:type', 'Unknown step type "%s".', s.type);
    end
end
tStart = [0 cumsum(dur)];
tEnd = tStart(end);

%% 2. Sample the path at 100 Hz and solve the joint angles
tc = (0:dtc:tEnd)';
if tc(end) < tEnd - 1e-9, tc(end+1) = tEnd; end
Qc = zeros(numel(tc), 6);
Pc = zeros(numel(tc), 3);
q = ik_robust(robot, flangeOf(tcp0), [0 0.4 1.8 0 -0.8 0]);   % elbow-up, wrist down
qStepStart = q;  qStepEnd = q;  iCur = 0;
for k = 1:numel(tc)
    i = min(find(tc(k) >= tStart(1:end-1), 1, 'last'), nS);
    tau = min(max(tc(k) - tStart(i), 0), dur(i));
    s = steps(i);
    if i ~= iCur                       % entering step i
        qStepStart = q; iCur = i;
        if strcmp(s.type, 'joint')
            qStepEnd = ik_robust(robot, flangeOf(s.pose), q);
        end
    end
    switch s.type
        case 'wait'
            % stay where the previous step ended
        case 'joint'
            q = qStepStart + (qStepEnd - qStepStart) * minjerk(tau / dur(i));
        case 'line'
            pa = pStart(i,:); pb = s.pose(:)';
            sl = path_fraction(s, tau, dur(i), norm(pb(1:3) - pa(1:3)));
            pk = pa + (pb - pa) * sl;
            q = ik_newton(robot, flangeOf(pk), q);
    end
    Qc(k,:) = q;
    Tk = robot.fkine(q).T * T6tcp;
    Pc(k,:) = Tk(1:3,4)';
end

%% 3. Spline to 1 kHz: q, qd, qdd
t = (0:dt:tEnd)';
pp  = spline(tc', [zeros(6,1) Qc' zeros(6,1)]);   % clamped: starts and ends at rest
pp1 = pp_deriv(pp);  pp2 = pp_deriv(pp1);
ref.t = t;
ref.q = ppval(pp, t)';  ref.qd = ppval(pp1, t)';  ref.qdd = ppval(pp2, t)';
Ts = robot.fkine(ref.q);               % TCP along the splined reference
ref.tcp = zeros(numel(t), 3);
for k = 1:numel(t)
    Tk = Ts(k).T * T6tcp;
    ref.tcp(k,:) = Tk(1:3,4)';
end
ref.name = name;
ref.stepStart = tStart(1:end-1);

%% 4. Gripper and airbrush signals
gripCmd = [steps.grip];  sprayCmd = [steps.spray];
if isfield(steps, 'obj'), objCmd = [steps.obj]; else, objCmd = ones(1, nS); end
ref.grip = zeros(size(t));  ref.spray = zeros(size(t));  ref.held = zeros(size(t));
g = 0;
for i = 1:nS
    in = t >= tStart(i) & t < tStart(i+1) + (i == nS)*dt;
    ramp = min((t(in) - tStart(i)) / W.grip.tRamp, 1);
    ref.grip(in) = g + (gripCmd(i) - g) * (1 - cos(pi*ramp)) / 2;   % smooth close / open
    g = gripCmd(i);
    ref.spray(in) = sprayCmd(i);
    ref.held(in) = objCmd(i);
end

%% 5. Checks
out = any(ref.q < cfg.qlim(:,1)' | ref.q > cfg.qlim(:,2)', 1);
if any(out)
    error('plan_task:limits', 'Task "%s" leaves the joint limits on J%s.', name, num2str(find(out)));
end
fold = 180 - rad2deg(abs(mod(ref.q(:,3) + pi, 2*pi) - pi));
wrist = rad2deg(min(abs(ref.q(:,5))));
% Spline vs. the exact path (only meaningful on straight lines, where linear
% interpolation of the 100 Hz samples is exact): should be micrometres.
isLine = false(size(t));
for i = find(strcmp({steps.type}, 'line'))
    isLine = isLine | (t >= tStart(i) & t <= tStart(i+1));
end
pathErr = max(vecnorm(ref.tcp(isLine,:) - interp1(tc, Pc, t(isLine)), 2, 2));
fprintf(['%s: %.1f s, elbow angle >= %.0f deg, |J5| >= %.0f deg (0 = wrist singular), ' ...
         'peak joint speed %.0f deg/s, spline vs path %.1e m\n'], ...
        name, tEnd, min(fold), wrist, rad2deg(max(abs(ref.qd(:)))), pathErr);
if min(fold) < 45
    warning('plan_task:fold', 'Elbow folds to %.0f deg: upper arm and forearm may touch.', min(fold));
end
if wrist < 5
    warning('plan_task:wrist', 'J5 passes within %.1f deg of the wrist singularity.', wrist);
end
if ~isempty(pathErr) && pathErr > 1e-4
    warning('plan_task:spline', 'Splined path deviates %.2g m from the straight lines.', pathErr);
end
end

%% -----------------------------------------------------------------------
function s = minjerk(x)
% Rest-to-rest quintic 0 -> 1 (zero velocity and acceleration at both ends).
x = min(max(x, 0), 1);
s = 10*x.^3 - 15*x.^4 + 6*x.^5;
end

function sl = path_fraction(s, tau, D, L)
% Fraction 0..1 of a straight line covered after tau seconds.
switch s.profile
    case 'minjerk'
        sl = minjerk(tau / D);
    case 'const'
        sl = tau / D;
    case 'accel'                       % v rises as (1 - cos), distance L in D = 2L/v
        v = s.speed;
        sl = v/2 * (tau - D/pi * sin(pi*tau/D)) / L;
    case 'decel'                       % mirror of 'accel'
        v = s.speed;  r = D - tau;
        sl = 1 - v/2 * (r - D/pi * sin(pi*r/D)) / L;
end
sl = min(max(sl, 0), 1);
end

function q = ik_newton(robot, T, q)
% Newton iterations on the full pose, seeded with the previous sample. Falls
% back to the multi-start ik_robust if it does not converge.
q0 = q;
for it = 1:30
    Tq = robot.fkine(q).T;
    e = [T(1:3,4) - Tq(1:3,4);
         0.5 * (cross(Tq(1:3,1), T(1:3,1)) + cross(Tq(1:3,2), T(1:3,2)) + cross(Tq(1:3,3), T(1:3,3)))];
    if norm(e) < 1e-11, return; end
    q = q + (robot.jacob0(q) \ e)';
end
q = ik_robust(robot, T, q0);
end

function d = pp_deriv(pp)
% Derivative of a (vector-valued) piecewise polynomial.
[br, co, l, k, dim] = unmkpp(pp);
dco = co(:, 1:k-1) .* (k-1:-1:1);
d = mkpp(br, dco, dim);
assert(l == numel(br) - 1);
end
