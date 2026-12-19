function tau = rne_dh(q, qd, qdd, P)
%RNE_DH  Inverse dynamics (recursive Newton-Euler), standard DH, code-generation ready.
%
%   tau = rne_dh(q, qd, qdd, P)
%
%   q, qd, qdd : 6x1 (or 1x6) joint position, velocity, acceleration (rad, rad/s, rad/s^2)
%   P          : parameter struct from dyn_params.m
%   tau        : 6x1 joint torque (N*m) needed for that motion:
%                tau = M(q)*qdd + C(q,qd)*qd + g(q) + Jr.*qdd + B.*qd + Tc.*tanh(qd/P.wTc)
%
%   Useful special cases:
%     g(q)            = rne_dh(q, 0, 0, P) with P.Jr, P.B, P.Tc irrelevant (qd = qdd = 0)
%     computed torque = rne_dh(q, qd, v, P)
%
%   Same algorithm as the Robotics Toolbox's SerialLink.rne (standard DH, link
%   frames at the distal joint), written without toolbox objects so it can run
%   in a MATLAB Function block or be ported to C. Checked against robot.rne by
%   verify_dynamics.m.
%
%   See also DYN_PARAMS, ROBOT_DYN.

q = q(:); qd = qd(:); qdd = qdd(:);
n  = 6;
z0 = [0; 0; 1];

Rm = zeros(3, 3, n);                   % rotation of frame i in frame i-1
ps = zeros(3, n);                      % origin of frame i from frame i-1, in frame i
for i = 1:n
    th = q(i) + P.offset(i);
    ct = cos(th); st = sin(th);
    ca = cos(P.alpha(i)); sa = sin(P.alpha(i));
    Rm(:,:,i) = [ct -st*ca  st*sa;
                 st  ct*ca -ct*sa;
                 0   sa     ca];
    ps(:,i) = [P.a(i); P.d(i)*sa; P.d(i)*ca];
end

% Forward recursion: velocities and accelerations of each link
w  = zeros(3,1); wd = zeros(3,1);
vd = P.g(:);                           % base "accelerates upward" at g = gravity
Fm = zeros(3, n); Nm = zeros(3, n);
for i = 1:n
    Rt  = Rm(:,:,i).';
    wd  = Rt * (wd + z0*qdd(i) + cross(w, z0*qd(i)));
    w   = Rt * (w + z0*qd(i));
    vd  = cross(wd, ps(:,i)) + cross(w, cross(w, ps(:,i))) + Rt*vd;
    r   = P.r(:,i);
    vc  = cross(wd, r) + cross(w, cross(w, r)) + vd;   % CoM acceleration
    Ii  = P.I(:,:,i);
    Fm(:,i) = P.m(i) * vc;
    Nm(:,i) = Ii*wd + cross(w, Ii*w);
end

% Backward recursion: forces and torques transmitted through each joint
f  = zeros(3,1); nn = zeros(3,1);
tau = zeros(n,1);
for i = n:-1:1
    if i == n
        R = eye(3);
    else
        R = Rm(:,:,i+1);
    end
    nn = R*(nn + cross(R.'*ps(:,i), f)) + cross(ps(:,i) + P.r(:,i), Fm(:,i)) + Nm(:,i);
    f  = R*f + Fm(:,i);
    tau(i) = nn.' * (Rm(:,:,i).' * z0);
end

% Actuator terms: reflected rotor inertia and joint friction
tau = tau + P.Jr(:).*qdd + P.B(:).*qd + P.Tc(:).*tanh(qd / P.wTc);
end
