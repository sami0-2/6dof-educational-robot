function [u, qdHat, qMeas] = joint_controller(ref, qTrue, grip, C)
%JOINT_CONTROLLER  One 1 kHz step of the joint controller (runs in arm_control.slx).
%
%   [u, qdHat, qMeas] = joint_controller(ref, qTrue, grip, C)
%
%   ref   : 18x1 reference [q_d; qd_d; qdd_d] (DH angles, rad)
%   qTrue : 6x1 true joint angles from the plant (only the encoder sees them)
%   grip  : load in the fingers, 0 (none) .. 1 (the 0.2 kg cube): the
%           gripper command times the held object's mass / the cube's mass.
%           The controller's model blends from C.P (tool only) to C.Pobj
%           (tool + cube) with it, as a real robot switches its payload data
%           when it grips. The torques are linear in the payload mass, so a
%           lighter object (Tower of Hanoi blocks) is modelled exactly by a
%           smaller blend (up to its centre being a little off the TCP).
%   C     : control_params()
%   u     : 6x1 motor torque command sent to the drivers (N*m, motor side)
%   qdHat : 6x1 estimated joint velocity (rad/s)
%   qMeas : 6x1 encoder reading (rad)
%
%   Per step:
%   1. Encoder: quantise the joint angle to the encoder resolution.
%   2. Velocity: backward difference, then a 100 Hz low-pass filter.
%   3. Control law, error e = q_d - q, integral eInt:
%      PID (C.type 1):  tau = Kp*e + Kd*e' + Ki*eInt + g(q)
%      CTC (C.type 2):  v   = qdd_d + Kd*e' + Kp*e + Ki*eInt
%                       tau = M(q)*v + C(q,qd)*qd + g(q) + friction(qd_d)
%      (M, C, g from rne_dh, which also adds the rotor inertia.)
%   4. Joint torque -> motor torque: u = tau / (G*eta), limited to the
%      driver's current limit. The integral is frozen while a joint is at
%      that limit (anti-windup).
%
%   State (previous reading, filtered velocity, integral) is kept in
%   persistent variables, which Simulink resets at the start of every run.
%
%   See also CONTROL_PARAMS, RNE_DH, BUILD_ARM_CONTROL.

persistent qPrev qdF eInt
ref = ref(:); qTrue = qTrue(:);
qd_d  = ref(7:12);  q_d = ref(1:6);  qdd_d = ref(13:18);
res   = C.qRes(:);

% 1. Encoder
qMeas = round(qTrue ./ res) .* res;
if isempty(qPrev)
    qPrev = qMeas; qdF = zeros(6,1); eInt = zeros(6,1);
end

% 2. Velocity estimate
qdRaw = (qMeas - qPrev) / C.Ts;
qPrev = qMeas;
qdF   = qdF + C.alphaV * (qdRaw - qdF);
qdHat = qdF;

% 3. Control law
e  = q_d - qMeas;
ed = qd_d - qdHat;
Kp = C.Kp(:); Kd = C.Kd(:); Ki = C.Ki(:);
g = min(max(grip, 0), 1);
if C.type == 1
    z = zeros(6,1);
    tau = Kp.*e + Kd.*ed + Ki.*eInt ...
          + (1-g)*rne_dh(qMeas, z, z, C.P) + g*rne_dh(qMeas, z, z, C.Pobj);
else
    v   = qdd_d + Kd.*ed + Kp.*e + Ki.*eInt;
    tau = (1-g)*rne_dh(qMeas, qdHat, v, C.P) + g*rne_dh(qMeas, qdHat, v, C.Pobj) ...
          + C.B(:).*qd_d + C.Tc(:).*tanh(qd_d / C.wTc);
end

% 4. Motor torque command, current limit, anti-windup
uRaw = tau ./ (C.G(:) .* C.eta(:));
uMax = C.uMax(:);
u    = min(max(uRaw, -uMax), uMax);
free = abs(uRaw) < uMax;               % integrate only joints that are not saturated
eInt = eInt + free .* e * C.Ts;
end
