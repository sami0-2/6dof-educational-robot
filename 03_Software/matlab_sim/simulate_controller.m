function res = simulate_controller(ctrlType, trajName, bandwidthHz, opts)
%SIMULATE_CONTROLLER  Run arm_control.slx with one controller on one trajectory.
%
%   res = simulate_controller(ctrlType, trajName)
%   res = simulate_controller(ctrlType, trajName, bandwidthHz)
%   res = simulate_controller(ctrlType, trajName, bandwidthHz, opts)
%
%   ctrlType : 'pid' or 'ctc' (see control_params)
%   trajName : 'hold', 'waypoints' or 'fast' (see ref_trajectory), or a
%              planned task, the struct from plan_task (task_pick_place,
%              task_paint, task_hanoi), which also carries the gripper
%              command ref.grip, and may carry ref.held (which object the
%              fingers close on) and ref.objects (the loose objects and
%              where they start; default: the cube at the pick spot)
%   opts     : robustness settings (all optional)
%     opts.model       : the controller's belief, passed to control_params
%                        (massScale, payloadMass, payloadOffset)
%     opts.payloadMass : payload REALLY on the flange in the simulated arm, kg
%                        (default 0), act.payloadOffset past the flange face
%
%   res fields:
%     t, q, qd, ref (q, qd at the same times), e (joint error, rad),
%     u (commanded motor torque), uApplied (after the speed limit), tool
%     position error eTool (m, from the Transform Sensor vs. FK of the reference),
%     and summary numbers:
%       rmsErrDeg, maxErrDeg (1x6), maxToolErrMm, rmsToolErrMm,
%       peakTorqueUse (1x6, max |u| / driver limit), satPct (1x6, % of time
%       the motor could not deliver the command).
%     grip (Nx1) gripper command, tcpP (Nx3 m) the TCP position, objP
%     (Nx3xM m) and objR (3x3xNxM) the pose of each of the M objects, and
%     cubeP / cubeR the same for object 1 (the cube), all in the DH base frame.
%
%   The arm always carries the gripper (workcell). Without ref.objects the
%   cube sits on the table at the pick spot; on the standard trajectories
%   the gripper stays open and the cube is never touched.
%
%   One object runs arm_control.slx, M objects arm_control_<M>obj.slx; each
%   is built first if it is missing or older than build_arm_control.m or
%   Assem1.slx.
%
%   See also BUILD_ARM_CONTROL, CONTROL_PARAMS, COMPARE_CONTROLLERS.

if nargin < 3 || isempty(bandwidthHz), bandwidthHz = 4; end
if nargin < 4, opts = struct(); end
if ~isfield(opts, 'model'), opts.model = struct(); end
if ~isfield(opts, 'payloadMass'), opts.payloadMass = 0; end
[robot, cfg] = robot_dh();
W = workcell();
if ischar(trajName) || isstring(trajName)
    ref = ref_trajectory(trajName);
else
    ref = trajName;  trajName = ref.name;
end
if ~isfield(ref, 'grip'), ref.grip = zeros(size(ref.t)); end
if ~isfield(ref, 'held'), ref.held = ones(size(ref.t)); end
if isfield(ref, 'objects')
    obj = ref.objects;
else                                   % the cube at the pick spot
    obj = struct('dims', W.obj.size*[1 1 1], 'mass', W.obj.mass, 'color', [0.85 0.2 0.15], ...
                 'graspOff', 0, 'p0', [W.obj.pickXY W.tableZ + W.obj.size/2], 'yaw0', W.obj.pickYaw);
end
nObj = size(obj.dims, 1);

if nObj == 1, mdl = 'arm_control'; else, mdl = sprintf('arm_control_%dobj', nObj); end
mdlFile = dir([mdl '.slx']);
srcFiles = [dir('build_arm_control.m'); dir('Assem1.slx')];
if isempty(mdlFile) || any([srcFiles.datenum] > mdlFile.datenum)
    build_arm_control(nObj);           % missing or older than its sources
end
ctrl = control_params(ctrlType, bandwidthHz, opts.model);
act  = actuator_params();
act.wTc = 0.01;                        % rad/s, Coulomb friction smoothing in the plant
% Pull-out curve as a table over JOINT speed (symmetric), one row per joint.
nPts = 201;
act.lutW = zeros(6, nPts); act.lutT = zeros(6, nPts);
for j = 1:6
    wj = linspace(-act.wMax(j), act.wMax(j), nPts) / act.G(j);
    act.lutW(j,:) = wj;
    act.lutT(j,:) = motor_torque_limit(act.G(j)*wj, act.Tpull0(j), act.wCorner(j), act.wMax(j));
end

% Simulink parameters must be numeric structs: drop the text fields.
assignin('base', 'ctrl', rmfield(ctrl, 'name'));
assignin('base', 'act', rmfield(act, 'motorName'));
assignin('base', 'ref_ts', timeseries([ref.q ref.qd ref.qdd], ref.t));
assignin('base', 'q0_sim_deg', rad2deg(cfg.toSim(ref.q(1,:))));
assignin('base', 'qlim_sim_deg', rad2deg(cfg.qlim + cfg.qSimHome(:)));   % hard stops
% Plant payload: point mass act.payloadOffset past the flange face, placed in
% J6's follower frame (where the Transform Sensor and the payload attach).
% A tiny mass stands in for "none" (avoids a zero-mass body).
assignin('base', 'payload_mass', max(opts.payloadMass, 1e-6));
T_J6_tool = tool_in_J6_frame(robot, cfg);
assignin('base', 'payload_pos', (T_J6_tool(1:3,:) * [0; 0; act.payloadOffset; 1])');
% Tool, objects, events (see build_arm_control section 2c)
assignin('base', 'wc', W);
assignin('base', 'tool_R', T_J6_tool(1:3,1:3));
assignin('base', 'tool_p', T_J6_tool(1:3,4)');
assignin('base', 'ob', struct('dims', obj.dims, 'mass', obj.mass(:), 'color', obj.color, ...
                              'graspOff', obj.graspOff(:)));
Rwb = cfg.T_world_base(1:3,1:3);
p0 = settled(obj, W);                  % resting on the table / on each other
assignin('base', 'obj_p0', (cfg.T_world_base(1:3,:) * [p0 ones(nObj,1)]')');
R0 = zeros(3, 3, nObj);
for k = 1:nObj, R0(:,:,k) = Rwb * Rz3(obj.yaw0(k)); end
assignin('base', 'obj_R0', R0);
held = round(ref.held(:));
has = held >= 1;                       % fingers on an object
closedHalf = W.tool.closedHalf * ones(size(held));
closedHalf(has) = obj.dims(held(has), 1) / 2;
fingerPos = W.tool.openHalf - ref.grip .* (W.tool.openHalf - closedHalf);
loadFrac = zeros(size(held));          % controller model: held mass / cube mass
mObj = obj.mass(:);
loadFrac(has) = ref.grip(has) .* mObj(held(has)) / W.obj.mass;
assignin('base', 'events_ts', timeseries([ref.grip fingerPos held loadFrac], ref.t));

tEnd = ref.t(end) + 0.5;               % half a second to settle after the end
out = sim(mdl, 'StopTime', num2str(tEnd), 'SrcWorkspace', 'base');

% Controller-rate signals (1 kHz) define the evaluation time base.
t  = out.log_u.Time;
res.t  = t;
res.u  = resample_ts(out.log_u, t);
res.qdHat = resample_ts(out.log_qdHat, t);
res.q  = cfg.fromSim(resample_ts(out.log_q, t));
res.qd = resample_ts(out.log_qd, t);
res.uApplied = resample_ts(out.log_uApplied, t);
refAll = resample_ts(out.log_ref, t);
res.ref.q  = refAll(:,1:6);
res.ref.qd = refAll(:,7:12);
res.e  = res.ref.q - res.q;

% Tool position error: sensor (World frame) vs. forward kinematics of the reference
tool = resample_ts(out.log_tool, t);
pRef = zeros(numel(t), 3);
for k = 1:numel(t)
    T = cfg.T_world_base * robot.fkine(res.ref.q(k,:)).T * cfg.T_tool_sensor;
    pRef(k,:) = T(1:3,4)';
end
res.eTool = vecnorm(tool - pRef, 2, 2);

% Gripper, objects and TCP, converted to the DH base frame
res.grip  = resample_ts(out.log_grip, t);
toDH = @(pw) (cfg.T_world_base \ [pw ones(size(pw,1),1)]')';
tp = toDH(resample_ts(out.log_tcp_p, t));   res.tcpP  = tp(:,1:3);
op = resample_ts(out.log_obj_p, t);         % N x 3M, World
res.objP = zeros(numel(t), 3, nObj);
for i = 1:nObj
    pk = toDH(op(:, 3*i-2:3*i));  res.objP(:,:,i) = pk(:,1:3);
end
nR = numel(out.log_obj_R.Time);
D = squeeze(out.log_obj_R.Data);           % 3x3xT (one object) or 9M x T / T x 9M
if ismatrix(D) && size(D,1) == nR && size(D,2) == 9*nObj, D = D.'; end
Rw = reshape(D, 3, 3, nObj, nR);           % each R stacked by columns, per object
k = interp1(out.log_obj_R.Time, 1:numel(out.log_obj_R.Time), t, 'previous', 'extrap');
res.objR = zeros(3, 3, numel(t), nObj);
for i = 1:nObj
    res.objR(:,:,:,i) = pagemtimes(Rwb.', squeeze(Rw(:,:,i,k)));
end
res.cubeP = res.objP(:,:,1);
res.cubeR = res.objR(:,:,:,1);
res.held  = interp1(ref.t, ref.held(:), t, 'previous', 'extrap');

res.name = sprintf('%s / %s', upper(ctrlType), trajName);
res.opts = opts;
res.rmsErrDeg  = rad2deg(sqrt(mean(res.e.^2)));
res.maxErrDeg  = rad2deg(max(abs(res.e)));
res.rmsToolErrMm = 1000 * sqrt(mean(res.eTool.^2));
res.maxToolErrMm = 1000 * max(res.eTool);
res.peakTorqueUse = max(abs(res.u)) ./ ctrl.uMax;
res.satPct = 100 * mean(abs(res.uApplied - res.u) > 1e-6);
end

function T = tool_in_J6_frame(robot, cfg)
% Tool frame {6} (flange face centre, z out of the flange) expressed in J6's
% follower frame, the frame the Transform Sensor, payload and gripper attach
% to. That frame is rigid with the tool frame, so one pose (q = 0) is enough.
smiData = load_smidata();
q = zeros(1, 6);
[~, ~, Tjoint] = sm_part_poses(smiData, cfg.toSim(q));
T = Tjoint(:,:,6) \ (cfg.T_world_base * robot.fkine(q).T);
end

function smiData = load_smidata() %#ok<STOUT> assigned by the data file
Assem1_DataFile;
end

function y = resample_ts(ts, t)
% Values of a logged timeseries at times t (previous sample, no smoothing).
% Vector signals may be logged as N x n or n x 1 x N; rows = time here.
D = squeeze(ts.Data);
if size(D,1) ~= numel(ts.Time), D = D.'; end
y = interp1(ts.Time, D, t, 'previous', 'extrap');
end

function p = settled(obj, W)
% Object start positions (DH base frame) from the touching positions obj.p0:
% each contact spring is compressed by the weight it carries (table:
% everything above; between two objects: the upper one and everything on it).
p = obj.p0;
n = size(p, 1);
g = 9.80665;
% below(i) = the object i rests on (0 = the table): the highest one under it
below = zeros(n, 1);
for i = 1:n
    best = -Inf;
    for j = 1:n
        if j ~= i && all(abs(p(i,1:2) - p(j,1:2)) < (obj.dims(i,1:2) + obj.dims(j,1:2))/2) ...
                && p(j,3) < p(i,3) && p(j,3) > best
            best = p(j,3);  below(i) = j;
        end
    end
end
carried = obj.mass(:);                 % mass each object's lower contact carries
for i = 1:n
    j = below(i);
    while j > 0, carried(j) = carried(j) + obj.mass(i); j = below(j); end
end
for i = 1:n
    j = i;
    while j > 0
        p(i,3) = p(i,3) - carried(j)*g/W.contact.k;
        j = below(j);
    end
end
end

function R = Rz3(a)
% 3x3 rotation about z by a (rad).
R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
end

