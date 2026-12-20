function P = dyn_params(robot, act, payloadMass, payloadOffset)
%DYN_PARAMS  Plain-struct dynamic parameters for rne_dh.m (controller model).
%
%   P = dyn_params(robot, act)                       % no payload
%   P = dyn_params(robot, act, payloadMass, payloadOffset)
%
%   robot : model from robot_dyn() (DH geometry + link masses/inertias)
%   act   : actuator_params() (rotor inertia Jr, friction B and Tc)
%   payloadMass   : point mass(es) at the flange, kg (default 0); a vector
%                   lumps several (e.g. tool + held object) into link 6
%   payloadOffset : their distances beyond the flange face along tool z, m
%                   (same length as payloadMass)
%
%   Pass act = [] to leave out the actuator terms (pure rigid body).
%
%   See also RNE_DH, ROBOT_DYN, ACTUATOR_PARAMS.

if nargin < 3, payloadMass = 0; end
if nargin < 4, payloadOffset = zeros(size(payloadMass)); end

n = robot.n;
P.a      = [robot.links.a];
P.d      = [robot.links.d];
P.alpha  = [robot.links.alpha];
P.offset = [robot.links.offset];
P.m      = [robot.links.m];
P.r      = zeros(3, n);
P.I      = zeros(3, 3, n);
for i = 1:n
    P.r(:,i)   = robot.links(i).r(:);
    P.I(:,:,i) = robot.links(i).I;
end
P.g = robot.gravity(:);

% Payload: lump each point mass into the last link (frame 6 = flange face).
% Parallel-axis theorem: link 6's inertia moves to the new combined CoM.
for k = 1:numel(payloadMass)
    mp = payloadMass(k);
    if mp <= 0, continue; end
    m6 = P.m(n); r6 = P.r(:,n); rp = [0; 0; payloadOffset(k)];
    mNew = m6 + mp;
    rNew = (m6*r6 + mp*rp) / mNew;
    d1 = r6 - rNew; d2 = rp - rNew;
    P.I(:,:,n) = P.I(:,:,n) + m6*((d1.'*d1)*eye(3) - d1*d1.') ...
                            + mp*((d2.'*d2)*eye(3) - d2*d2.');
    P.m(n) = mNew; P.r(:,n) = rNew;
end

if isempty(act)
    P.Jr = zeros(1, n); P.B = zeros(1, n); P.Tc = zeros(1, n);
else
    P.Jr = act.Jr; P.B = act.B; P.Tc = act.Tc;
end
P.wTc = 0.01;      % rad/s, smooths the Coulomb step: Tc*tanh(qd/wTc)
end
