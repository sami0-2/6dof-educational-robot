function q = ik_robust(robot, T, q0, nTries)
%IK_ROBUST  Numerical IK with multiple starting guesses.
%
%   q = ik_robust(robot, T, q0)          % T: 4x4 or SE3 target, q0: 1x6 seed
%   q = ik_robust(robot, T, q0, nTries)  % default nTries = 60
%
%   Tries q0 first, then q0 plus random perturbations. Among the solutions
%   that reach T (pose error < 1e-6), returns the one closest to q0 in
%   joint space, so the arm stays near the posture you asked for.
%   Solutions outside the joint limits (robot.qlim, from robot_dh) are
%   shifted by 2*pi where that brings them inside, otherwise rejected.
%   Errors if no start gives a solution within the limits.
%
%   See also ROBOT_DH, SERIALLINK/IKINE.

if nargin < 4, nTries = 60; end
if isa(T, 'SE3'), T = T.T; end
qlim = robot.qlim;                         % 6x2 [min max], rad
if ~isequal(size(qlim), [6 2]) || ~any(qlim(:))
    qlim = repmat([-inf inf], 6, 1);       % no limits set
end

rng_state = rng; rng(0);                   % repeatable
wstate = warning('off', 'all');
cleanup = onCleanup(@() restore(wstate, rng_state));

best = []; bestDist = inf;
for k = 1:nTries
    if k == 1
        seed = q0;
    else
        seed = q0 + (rand(1,6) - 0.5) * pi * min(1, k/20);  % widen the search gradually
    end
    try
        qk = robot.ikine(T, 'q0', seed, 'ilimit', 1000, 'rlimit', 500);
    catch
        continue
    end
    if isempty(qk) || any(~isfinite(qk)), continue; end
    Tk = robot.fkine(qk).T;
    if norm(Tk - T, 'fro') > 1e-6, continue; end
    qk = q0 + wrapToPi_(qk - q0);              % same angles, nearest to q0
    [qk, ok] = fit_limits_(qk, qlim);
    if ~ok, continue; end
    d = norm(qk - q0);
    if d < bestDist, best = qk; bestDist = d; end
    if k == 1, break; end                      % the seed itself worked
end
if isempty(best)
    error('ik_robust: no IK solution within the joint limits. Target may be out of reach.');
end
q = best;
end

function [q, ok] = fit_limits_(q, qlim)
% Shift each joint by 0, -2*pi or +2*pi (same pose), keeping the first that fits.
for j = 1:numel(q)
    for s = [0 -2*pi 2*pi]
        if q(j) + s >= qlim(j,1) && q(j) + s <= qlim(j,2)
            q(j) = q(j) + s;
            break
        end
    end
end
ok = all(q(:) >= qlim(:,1) & q(:) <= qlim(:,2));
end

function a = wrapToPi_(a)
a = mod(a + pi, 2*pi) - pi;
end

function restore(wstate, rng_state)
warning(wstate); rng(rng_state);
end
