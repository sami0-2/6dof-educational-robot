function C = control_params(type, bandwidthHz, model)
%CONTROL_PARAMS  Gains and settings for joint_controller.m.
%
%   C = control_params('pid')        % PID + gravity compensation (independent joint)
%   C = control_params('ctc')        % computed-torque control (model based)
%   C = control_params(type, bandwidthHz)   % default bandwidth 4 Hz
%   C = control_params(type, bandwidthHz, model)
%
%   model : what the controller BELIEVES about the arm (robustness tests).
%     model.massScale   : factor on every link mass and inertia (default 1 =
%                         exact; 0.8 = controller thinks links are 20 % lighter)
%     model.payloadMass : payload the controller knows about, kg (default 0)
%     model.payloadOffset : its distance past the flange face, m (default
%                         act.payloadOffset)
%   Motor data (rotor inertia, friction) are taken as known: they come from
%   datasheets, the link masses come from the CAD estimate.
%
%   TOOL AND HELD OBJECT (workcell): the gripper is always on the arm, and the
%   controller knows its mass and centre of mass (a real robot's "tool data").
%   C.P is the model with the tool; C.Pobj adds the cube at the grasp centre.
%   joint_controller blends between them with the gripper command, so the
%   controller expects the cube's weight exactly while it holds it.
%
%   TUNING RULE (pole placement)
%   Target: each joint error behaves like  e''' + 3w e'' + 3w^2 e' + w^3 e = 0,
%   i.e. three real poles at s = -w (critically damped, no overshoot),
%   w = 2*pi*bandwidthHz.
%     CTC : the full model M(q) cancels the inertia exactly at every pose, so
%           the gains act on acceleration and need no inertia:
%           Kp = 3*w^2,   Kd = 3*w,   Ki = w^3.
%     PID : sees each joint as a single inertia J, but J changes with the pose
%           (the base joint J1 by a factor of ~60 between arm upright and arm
%           stretched out). Fixed gains must stay stable over the whole range
%           [Jmin, Jmax] (rotor inertia included), so:
%           Kp = 3*Jmin*w^2, Kd = 3*Jmin*w    -> exact target at Jmin, slower
%                                                 (but stable) at larger J;
%           Ki = min(Jmin*w^3, 0.5*Kp*Kd/Jmax) -> the integral is capped so that
%                                                 J*s^3 + Kd*s^2 + Kp*s + Ki stays
%                                                 stable up to Jmax (Routh:
%                                                 Kp*Kd > J*Ki), with a 2x margin.
%   So the PID is exactly as fast as CTC only at the smallest inertia; the
%   comparison shows what the model buys at every other pose.
%
%   Bandwidth limits: the controller runs at 1 kHz and the velocity
%   estimate is filtered at 100 Hz, so w should stay well below both
%   (a factor of ~10 to the filter); 2-6 Hz is a sensible range here.
%
%   See also JOINT_CONTROLLER, ACTUATOR_PARAMS, RUN_CONTROLLER.

if nargin < 2, bandwidthHz = 4; end
act   = actuator_params();
if nargin < 3, model = struct(); end
if ~isfield(model, 'massScale'), model.massScale = 1; end
if ~isfield(model, 'payloadMass'), model.payloadMass = 0; end
if ~isfield(model, 'payloadOffset'), model.payloadOffset = act.payloadOffset; end

[robot, cfg] = robot_dyn();
for i = 1:robot.n                      % the controller's (possibly wrong) belief
    robot.links(i).m = model.massScale * robot.links(i).m;
    robot.links(i).I = model.massScale * robot.links(i).I;
end
C.qSimHome = cfg.qSimHome;             % Simscape angle = DH angle + qSimHome

switch lower(type)
    case 'pid', C.type = 1;
    case 'ctc', C.type = 2;
    otherwise, error('control_params:type', 'type must be ''pid'' or ''ctc''.');
end
C.name = lower(type);

% --- Timing and sensing -------------------------------------------------
C.Ts     = 1e-3;                       % s, control period (1 kHz)
C.qRes   = act.qRes;                   % encoder resolution at the joint, rad
C.fcVel  = 100;                        % Hz, velocity-estimate low-pass cutoff
C.alphaV = C.Ts / (C.Ts + 1/(2*pi*C.fcVel));   % first-order filter coefficient

% --- Drive --------------------------------------------------------------
C.G    = act.G;
C.eta  = act.eta;
C.uMax = act.Tpull0;                   % driver current limit, as motor torque (N*m)

% --- Controller model ---------------------------------------------------
% Rigid body + rotor inertia, no friction: friction is fed forward separately
% from the DESIRED velocity (the measured one is too noisy near zero).
W = workcell();
mK = [W.tool.mass model.payloadMass];  rK = [W.tool.com model.payloadOffset];
C.P    = dyn_params(robot, act, mK, rK);
C.Pobj = dyn_params(robot, act, [mK W.obj.mass], [rK W.tool.tcp]);
C.P.B = zeros(1,6); C.P.Tc = zeros(1,6);
C.Pobj.B = zeros(1,6); C.Pobj.Tc = zeros(1,6);
C.B   = act.B;  C.Tc = act.Tc;  C.wTc = 0.01;

% --- Gains --------------------------------------------------------------
w = 2*pi*bandwidthHz;
C.bandwidthHz = bandwidthHz;
if C.type == 1
    % Range of each joint's inertia over random poses (plus the upright pose).
    rng(5);
    Q = [zeros(1,6); (rand(500,6) - 0.5) * 2*pi];
    Jd = zeros(size(Q));
    for k = 1:size(Q,1)
        Jd(k,:) = diag(robot.inertia(Q(k,:)))' + act.Jr;
    end
    Jmin = min(Jd); Jmax = max(Jd);
    C.J  = [Jmin; Jmax];
    C.Kp = 3*Jmin*w^2;  C.Kd = 3*Jmin*w;
    C.Ki = min(Jmin*w^3, 0.5*C.Kp.*C.Kd./Jmax);
else
    C.J  = ones(2,6);
    C.Kp = 3*w^2*ones(1,6);  C.Kd = 3*w*ones(1,6);  C.Ki = w^3*ones(1,6);
end
end
