function res = simulate_controller(ctrlType, trajName, bandwidthHz)
%SIMULATE_CONTROLLER  Run arm_control.slx with one controller on one trajectory.
%
%   res = simulate_controller(ctrlType, trajName)
%   res = simulate_controller(ctrlType, trajName, bandwidthHz)
%
%   ctrlType : 'pid' or 'ctc' (see control_params)
%   trajName : 'hold', 'waypoints' or 'fast' (see ref_trajectory)
%
%   res fields:
%     t, q, qd, ref (q, qd at the same times), e (joint error, rad),
%     u (commanded motor torque), uApplied (after the speed limit), tool
%     position error eTool (m, from the Transform Sensor vs. FK of the reference),
%     and summary numbers:
%       rmsErrDeg, maxErrDeg (1x6), maxToolErrMm, rmsToolErrMm,
%       peakTorqueUse (1x6, max |u| / driver limit), satPct (1x6, % of time
%       the motor could not deliver the command).
%
%   Builds arm_control.slx first if it is missing or older than
%   build_arm_control.m or Assem1.slx.
%
%   See also BUILD_ARM_CONTROL, CONTROL_PARAMS, COMPARE_CONTROLLERS.

if nargin < 3, bandwidthHz = 4; end
mdlFile = dir('arm_control.slx');
srcFiles = [dir('build_arm_control.m'); dir('Assem1.slx')];
if isempty(mdlFile) || any([srcFiles.datenum] > mdlFile.datenum)
    evalin('base', 'build_arm_control');   % missing or older than its sources
end

[robot, cfg] = robot_dh();
ref  = ref_trajectory(trajName);
ctrl = control_params(ctrlType, bandwidthHz);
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

tEnd = ref.t(end) + 0.5;               % half a second to settle after the end
out = sim('arm_control', 'StopTime', num2str(tEnd), 'SrcWorkspace', 'base');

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

res.name = sprintf('%s / %s', upper(ctrlType), trajName);
res.rmsErrDeg  = rad2deg(sqrt(mean(res.e.^2)));
res.maxErrDeg  = rad2deg(max(abs(res.e)));
res.rmsToolErrMm = 1000 * sqrt(mean(res.eTool.^2));
res.maxToolErrMm = 1000 * max(res.eTool);
res.peakTorqueUse = max(abs(res.u)) ./ ctrl.uMax;
res.satPct = 100 * mean(abs(res.uApplied - res.u) > 1e-6);
end

function y = resample_ts(ts, t)
% Values of a logged timeseries at times t (previous sample, no smoothing).
% Vector signals may be logged as N x n or n x 1 x N; rows = time here.
D = squeeze(ts.Data);
if size(D,1) ~= numel(ts.Time), D = D.'; end
y = interp1(ts.Time, D, t, 'previous', 'extrap');
end
