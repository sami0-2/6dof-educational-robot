%VERIFY_URDF  Check the generated URDF against robot_dh / robot_dyn and the CAD.
%
%   verify_urdf      (run from 03_Software/matlab_sim, after export_urdf)
%
%   Prints PASS, or calls error on FAIL, so matlab -batch "verify_urdf" exits
%   non-zero.
%   Check 1  Kinematics: tool0 pose from the URDF vs robot_dh fkine at random
%            joint angles (the URDF zero pose, axes and directions match DH).
%   Check 2  Joint limits: URDF position and velocity limits vs cfg.qlim / qdMaxRef.
%   Check 3  Dynamics: URDF inverse dynamics (Robotics System Toolbox) vs RTB
%            rne of robot_dyn at random q, qd, qdd, and total mass vs cfg.massRef.
%   Check 4  Meshes: volume and centroid of each STL vs the CAD mass and CoM.
%            All parts must give the same density and the centroid must sit on
%            the CAD CoM, which proves the meshes are in metres and in their part
%            frames.
%   Needs the Robotics System Toolbox (importrobot).
%
%   See also EXPORT_URDF, VERIFY_DH, VERIFY_DYNAMICS.

clear; clc;

%% 1. Load both models
pkgDir   = fullfile(pwd, '..', 'ros2_ws', 'src', 'eduarm_description');
urdfFile = fullfile(pkgDir, 'urdf', 'eduarm.urdf');
meshDir  = fullfile(pkgDir, 'meshes');
assert(isfile(urdfFile), 'verify_urdf:missing', 'No %s: run export_urdf first.', urdfFile);

[robot, cfg, ~] = robot_dyn();
urdf = importrobot(urdfFile, 'DataFormat', 'row', 'MeshPath', {meshDir});
urdf.Gravity = [0 0 -9.80665];               % base_link z is up
Assem1_DataFile;                             % smiData, for Check 4

rng(1);
N = 500;
qs = cfg.qlim(:,1)' + rand(N, 6) .* diff(cfg.qlim, 1, 2)';
fails = {};

%% 2. Check 1: kinematics
errP = 0; errR = 0;
for k = 1:N
    Tu = getTransform(urdf, qs(k,:), 'tool0', 'base_link');
    Td = robot.fkine(qs(k,:)).T;
    errP = max(errP, norm(Tu(1:3,4) - Td(1:3,4)));
    errR = max(errR, norm(Tu(1:3,1:3) - Td(1:3,1:3), 'fro'));
end
fprintf('Check 1  tool0 pose, %d random q:   max position error %.2e m, rotation error %.2e\n', N, errP, errR);
if errP > 1e-9 || errR > 1e-9, fails{end+1} = 'Check 1 kinematics'; end

%% 3. Check 2: joint limits
lim = zeros(6, 2);
for i = 1:6
    lim(i,:) = urdf.getBody(sprintf('link%d', i)).Joint.PositionLimits;
end
errL = max(abs(lim - cfg.qlim), [], 'all');
txt = fileread(urdfFile);
vel = cellfun(@(c) str2double(c{1}), regexp(txt, 'velocity="([^"]+)"', 'tokens'));
errV = max(abs(vel(:)' - cfg.qdMaxRef));
fprintf('Check 2  limits:                     position error %.2e rad, velocity error %.2e rad/s\n', errL, errV);
if errL > 1e-9 || errV > 1e-9 || numel(vel) ~= 6, fails{end+1} = 'Check 2 limits'; end

%% 4. Check 3: dynamics
errT = 0;
for k = 1:100
    q = qs(k,:); qd = 2*randn(1,6); qdd = 5*randn(1,6);
    tauU = inverseDynamics(urdf, q, qd, qdd);
    tauR = robot.rne(q, qd, qdd);
    errT = max(errT, max(abs(tauU - tauR)));
end
mTot = sum(cellfun(@(b) b.Mass, urdf.Bodies));
fprintf('Check 3  inverse dynamics, 100 states: max torque error %.2e N*m; total mass %.3f kg (ref %g)\n', ...
        errT, mTot, cfg.massRef);
if errT > 1e-6, fails{end+1} = 'Check 3 dynamics'; end
if abs(mTot - cfg.massRef) > 1e-6, fails{end+1} = 'Check 3 total mass'; end

%% 5. Check 4: meshes vs CAD mass properties
parts = {'Base', 'Base_joint', 'Shoulder', 'Elbow', 'Wrist_roll', 'Wrist_yaw', 'Wrist_pitch'};
rho = zeros(1, 7); errC = zeros(1, 7);
fprintf('Check 4  meshes:\n');
for k = 1:7
    TR = stlread(fullfile(meshDir, lower(parts{k}) + ".stl"));
    P = TR.Points; F = TR.ConnectivityList;
    a = P(F(:,1),:); b = P(F(:,2),:); c = P(F(:,3),:);
    v = dot(a, cross(b, c, 2), 2) / 6;               % signed tetrahedron volumes
    V = sum(v);
    cen = sum(v .* (a + b + c) / 4, 1) / V;
    s = smiData.Solid(strcmp([smiData.Solid.ID], parts{k} + "*:*Default"));
    rho(k)  = s.mass / V;
    errC(k) = norm(cen - s.CoM / 1000);
    fprintf('         %-12s %6d triangles, volume %9.3e m^3, density %6.0f kg/m^3, centroid error %.2f mm\n', ...
            parts{k}, size(F,1), V, rho(k), 1000*errC(k));
end
spread = (max(rho) - min(rho)) / median(rho);
if any(rho <= 0) || spread > 0.05, fails{end+1} = 'Check 4 mesh volume/units'; end
if max(errC) > 1e-3, fails{end+1} = 'Check 4 mesh frame (centroid)'; end

%% 6. Verdict
if isempty(fails)
    fprintf('\nPASS: the URDF matches robot_dh / robot_dyn and the CAD meshes.\n');
else
    error('verify_urdf:fail', 'FAIL: %s', strjoin(fails, ', '));
end
