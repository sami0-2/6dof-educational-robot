%BUILD_ARM_CONTROL  Generate arm_control.slx: the torque-driven arm in closed loop.
%
%   Starts from Assem1.slx (the CAD export, left unchanged on disk) and
%   saves the result as arm_control.slx. Re-run this script after any
%   re-export of Assem1.slx; never edit arm_control.slx by hand.
%
%   Signal flow (one 1 kHz controller, six actuators, Simscape arm):
%
%     Reference [q_d qd_d qdd_d] ---> Controller (MATLAB Function, joint_controller.m)
%     Simscape joint angles q  ----->   encoder quantisation, velocity estimate,
%                                       PID or computed torque -> motor torque u
%                                          |
%                                     one-sample delay (computation time, as on
%                                     real hardware)
%                                          |
%     Actuator j (Simscape network, per joint, all joint-side quantities):
%        u_applied = clamp(u, +/- Tmax(qd))     stepper pull-out curve (PS lookup table)
%        G*eta*u_applied                        gearbox -> Ideal Torque Source
%        Inertia Jr = Jm*G^2                    rotor inertia seen at the joint
%        Rotational Friction (B, Tc)            gearbox/bearing friction
%        Rotational Multibody Interface         ties this 1-D shaft to the
%                                               joint: same speed, its net
%                                               torque drives the joint
%
%   The actuator is a physical rotational network (not Simulink blocks), so
%   the rotor inertia is a real state solved together with the arm and
%   Simulink has no algebraic loop to iterate.
%
%   Workspace variables the model reads when it runs (set by simulate_controller):
%     ctrl       control_params() without text fields
%     act        actuator_params() + wTc (friction breakaway speed), lutW, lutT
%                (pull-out curve tables)
%     ref_ts     timeseries of [q qd qdd] (DH angles)
%     q0_sim_deg 1x6 initial Simscape joint angles, deg
%     qlim_sim_deg 6x2 joint hard stops [lower upper], Simscape angles, deg
%                (cfg.qlim from robot_dh, shifted by cfg.qSimHome)
%     payload_mass point mass on the flange, kg (robustness tests; ~0 = none)
%     payload_pos  1x3 its position in J6's follower frame, m
%
%   Run from this folder:  build_arm_control
%
%   See also SIMULATE_CONTROLLER, JOINT_CONTROLLER, ACTUATOR_PARAMS.

clear; clc;
[~, cfg] = robot_dh();
src = 'Assem1';
mdl = 'arm_control';

if bdIsLoaded(mdl), close_system(mdl, 0); end
if bdIsLoaded(src), close_system(src, 0); end
load_system(src);
save_system(src, mdl);                 % from here on the open model is arm_control
load_system('nesl_utility'); load_system('fl_lib'); load_system('simulink');
PSF = 'fl_lib/Physical Signals/Functions/';
PSN = 'fl_lib/Physical Signals/Nonlinear Operators/';
ROT_EL  = 'fl_lib/Mechanical/Rotational Elements/';
ROT_SRC = 'fl_lib/Mechanical/Mechanical Sources/';
ROT_MBI = 'fl_lib/Mechanical/Multibody Interfaces/';

%% 1. Remove the motion-input chain and the displays
old = [find_system(mdl, 'SearchDepth', 1, 'BlockType', 'FromWorkspace');
       find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Demux');
       find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Display');
       find_system(mdl, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^Simulink-PS\sConverter')];
for k = 1:numel(old)
    delete_block_and_lines(old{k});
end

%% 2. Joints and actuators
for j = 1:6
    blk = [mdl '/' cfg.simscapeBlocks{j}];
    set_param(blk, 'TorqueActuationMode', 'InputTorque', 'MotionActuationMode', 'ComputedMotion', ...
              'SensePosition', 'on', 'SenseVelocity', 'on', 'SenseAcceleration', 'off', ...
              'SenseTorqueForce', 'off', ...
              'PositionTargetSpecify', 'on', 'PositionTargetPriority', 'High', ...
              'PositionTargetValue', sprintf('q0_sim_deg(%d)', j), 'PositionTargetValueUnits', 'deg', ...
              'VelocityTargetSpecify', 'on', 'VelocityTargetPriority', 'High', ...
              'VelocityTargetValue', '0');
    % Hard stops at the joint limits (robot_dh cfg.qlim, in Simscape angles).
    % Simscape's default contact: 1e4 N*m/deg stiffness, 10 N*m/(deg/s) damping.
    set_param(blk, 'LowerLimitSpecify', 'on', 'UpperLimitSpecify', 'on', ...
              'LowerLimitBound', sprintf('qlim_sim_deg(%d,1)', j), 'LowerLimitBoundUnits', 'deg', ...
              'UpperLimitBound', sprintf('qlim_sim_deg(%d,2)', j), 'UpperLimitBoundUnits', 'deg');
    ph = get_param(blk, 'PortHandles');
    assert(numel(ph.LConn) == 2 && numel(ph.RConn) == 3, 'Unexpected port layout on %s', blk);
    pQ = ph.RConn(2); pW = ph.RConn(3); pTau = ph.LConn(2);

    a = @(name) sprintf('act.%s(%d)', name, j);           % workspace parameter of joint j
    nm = @(s) sprintf('%s/J%d_%s', mdl, j, s);

    % Sensors to Simulink
    qOut = add_block('nesl_utility/PS-Simulink Converter', nm('q_out'), 'Unit', 'rad');
    wOut = add_block('nesl_utility/PS-Simulink Converter', nm('qd_out'), 'Unit', 'rad/s');
    uOut = add_block('nesl_utility/PS-Simulink Converter', nm('u_applied_out'), 'Unit', 'N*m');

    % Motor command from the controller
    uIn = add_block('nesl_utility/Simulink-PS Converter', nm('u_in'), 'Unit', 'N*m', ...
                    'FilteringAndDerivatives', 'zero');

    % Pull-out curve: Tmax(qd) from a table; command clamped to +/- Tmax
    lut = add_block('fl_lib/Physical Signals/Lookup Tables/PS Lookup Table (1D)', nm('Tmax'), ...
                    'x', sprintf('act.lutW(%d,:)', j), 'x_unit', 'rad/s', ...
                    'f', sprintf('act.lutT(%d,:)', j), 'f_unit', 'N*m', ...
                    'extrap_method', 'simscape.enum.extrapolation.nearest');
    neg  = add_block([PSF 'PS Gain'], nm('minus_Tmax'), 'gain', '-1');
    umin = add_block([PSN 'PS Min'], nm('clamp_hi'));
    umax = add_block([PSN 'PS Max'], nm('clamp_lo'));

    % Gearbox output torque G*eta*u_applied drives a 1-D rotational network
    % that shares the joint's relative motion (Rotational Multibody Interface):
    % rotor inertia Jr and friction (B, Tc) sit on that shaft as physical blocks.
    gear = add_block([PSF 'PS Gain'], nm('gearbox'), 'gain', sprintf('act.G(%d)*act.eta(%d)', j, j));
    src  = add_block([ROT_SRC 'Ideal Torque Source'], nm('motor_torque'));
    rmi  = add_block([ROT_MBI 'Rotational Multibody Interface'], nm('joint_interface'));
    gnd  = add_block([ROT_EL 'Mechanical Rotational Reference'], nm('frame_ref'));
    inr  = add_block([ROT_EL 'Inertia'], nm('rotor_inertia'), 'inertia', a('Jr'), 'inertia_unit', 'kg*m^2');
    fr   = add_block([ROT_EL 'Rotational Friction'], nm('friction'), ...
                     'brkwy_trq', sprintf('1.1*act.Tc(%d)', j), 'brkwy_trq_unit', 'N*m', ...
                     'Col_trq', a('Tc'), 'Col_trq_unit', 'N*m', ...
                     'visc_coef', a('B'), 'visc_coef_unit', 'N*m*s/rad', ...
                     'brkwy_vel', 'act.wTc', 'brkwy_vel_unit', 'rad/s');

    P = @(h) get_param(h, 'PortHandles');
    add_line(mdl, pQ, P(qOut).LConn(1));
    add_line(mdl, pW, P(wOut).LConn(1));
    add_line(mdl, pW, P(lut).LConn(1));
    add_line(mdl, P(lut).RConn(1), P(neg).LConn(1));
    add_line(mdl, P(uIn).RConn(1), P(umin).LConn(1));
    add_line(mdl, P(lut).RConn(1), P(umin).LConn(2));
    add_line(mdl, P(umin).RConn(1), P(umax).LConn(1));
    add_line(mdl, P(neg).RConn(1), P(umax).LConn(2));
    add_line(mdl, P(umax).RConn(1), P(uOut).LConn(1));
    add_line(mdl, P(umax).RConn(1), P(gear).LConn(1));
    add_line(mdl, P(gear).RConn(1), P(src).RConn(1));      % S: torque command
    % Interface: w (joint velocity) in, t (joint torque) out; C = frame, R = shaft
    add_line(mdl, pW, P(rmi).RConn(1));
    add_line(mdl, P(rmi).LConn(1), pTau);
    add_line(mdl, P(rmi).LConn(2), P(gnd).LConn(1));
    add_line(mdl, P(src).RConn(2), P(gnd).LConn(1));       % source C -> frame
    add_line(mdl, P(src).LConn(1), P(rmi).RConn(2));       % source R -> shaft
    add_line(mdl, P(inr).LConn(1), P(rmi).RConn(2));
    add_line(mdl, P(fr).LConn(1), P(rmi).RConn(2));        % friction R -> shaft
    add_line(mdl, P(fr).RConn(1), P(gnd).LConn(1));        % friction C -> frame
end

%% 2b. Payload: point mass on the flange (robustness tests)
% Rigid Transform + point-mass Inertia on J6's follower frame, the same frame
% the Transform Sensor measures. Mass and position come from the workspace.
sens = find_system(mdl, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^Transform\s*Sensor');
assert(isscalar(sens),'Expected one Transform Sensor in %s', mdl);
pyOff = add_block('sm_lib/Frames and Transforms/Rigid Transform', [mdl '/Payload_offset'], ...
                  'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', 'payload_pos', ...
                  'TranslationCartesianOffsetUnits', 'm');
pyMass = add_block('sm_lib/Body Elements/Inertia', [mdl '/Payload'], ...
                   'InertiaType', 'PointMass', 'Mass', 'payload_mass', 'MassUnits', 'kg');
add_line(mdl, get_param(sens{1}, 'PortHandles').RConn(1), get_param(pyOff, 'PortHandles').LConn(1));
phM = get_param(pyMass, 'PortHandles');               % Inertia has one frame port
add_line(mdl, get_param(pyOff, 'PortHandles').RConn(1), [phM.LConn phM.RConn]);

%% 3. Simulink side: reference, controller, delay, logging
add_block('simulink/Signal Routing/Mux', [mdl '/MuxQ'], 'Inputs', '6');
add_block('simulink/Signal Routing/Mux', [mdl '/MuxQd'], 'Inputs', '6');
add_block('simulink/Signal Routing/Mux', [mdl '/MuxUapplied'], 'Inputs', '6');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxU'], 'Outputs', '6');
for j = 1:6
    add_line(mdl, sprintf('J%d_q_out/1', j), sprintf('MuxQ/%d', j), 'autorouting', 'on');
    add_line(mdl, sprintf('J%d_qd_out/1', j), sprintf('MuxQd/%d', j), 'autorouting', 'on');
    add_line(mdl, sprintf('J%d_u_applied_out/1', j), sprintf('MuxUapplied/%d', j), 'autorouting', 'on');
    add_line(mdl, sprintf('DemuxU/%d', j), sprintf('J%d_u_in/1', j), 'autorouting', 'on');
end

add_block('simulink/Sources/From Workspace', [mdl '/Reference'], 'VariableName', 'ref_ts', ...
          'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value');
add_matlab_function([mdl '/Controller'], ...
    ['function [u, qdHat, qMeas] = Controller(ref, qSim, ctrl)' newline ...
     '%Joint controller, runs every ctrl.Ts. See joint_controller.m.' newline ...
     '% Simscape joint angles -> DH angles (cfg.fromSim); the controller works in DH.' newline ...
     'q = qSim(:) - ctrl.qSimHome(:);' newline ...
     '[u, qdHat, qMeas] = joint_controller(ref, q, ctrl);' newline], 'ctrl', 'ctrl.Ts');
add_block('simulink/Discrete/Delay', [mdl '/ComputeDelay'], 'DelayLength', '1', ...
          'InitialCondition', '0', 'SampleTime', 'ctrl.Ts');

add_line(mdl, 'Reference/1', 'Controller/1', 'autorouting', 'on');
add_line(mdl, 'MuxQ/1', 'Controller/2', 'autorouting', 'on');
add_line(mdl, 'Controller/1', 'ComputeDelay/1', 'autorouting', 'on');
add_line(mdl, 'ComputeDelay/1', 'DemuxU/1', 'autorouting', 'on');

logs = {'MuxQ/1', 'log_q'; 'MuxQd/1', 'log_qd'; 'ComputeDelay/1', 'log_u'; ...
        'Controller/2', 'log_qdHat'; 'MuxUapplied/1', 'log_uApplied'; 'Reference/1', 'log_ref'};
for k = 1:size(logs,1)
    add_block('simulink/Sinks/To Workspace', [mdl '/' logs{k,2}], 'VariableName', logs{k,2}, ...
              'SaveFormat', 'Timeseries');
    add_line(mdl, logs{k,1}, [logs{k,2} '/1'], 'autorouting', 'on');
end

% Tool position from the Transform Sensor (Simscape World frame, m)
conv = sprintf('PS-Simulink\nConverter');
add_block('simulink/Signal Routing/Mux', [mdl '/MuxTool'], 'Inputs', '3');
add_block('simulink/Sinks/To Workspace', [mdl '/log_tool'], 'VariableName', 'log_tool', ...
          'SaveFormat', 'Timeseries');
srcs = {conv, [conv '1'], [conv '2']};
for k = 1:3
    add_line(mdl, [srcs{k} '/1'], sprintf('MuxTool/%d', k), 'autorouting', 'on');
end
add_line(mdl, 'MuxTool/1', 'log_tool/1', 'autorouting', 'on');

%% 4. Solver, layout, save
% Zero-crossing detection off: when a motor saturates, its command equals the
% pull-out torque exactly and the clamp would chatter between two equal values.
% Accuracy comes from MaxStep (1 ms, the controller period) instead.
set_param(mdl, 'Solver', 'ode23t', 'MaxStep', '1e-3', 'RelTol', '1e-4', 'StopTime', '10', ...
          'ZeroCrossControl', 'DisableAll');
Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl);
close_system(mdl, 0);
fprintf('Built %s.slx\n', mdl);

%% -----------------------------------------------------------------------
function add_matlab_function(path, code, paramName, sampleTime)
% Discrete MATLAB Function block whose struct parameter comes from the workspace.
add_block('simulink/User-Defined Functions/MATLAB Function', path);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', path);
ch.Script = code;
ch.ChartUpdate = 'DISCRETE';
ch.SampleTime  = sampleTime;
d = ch.find('-isa', 'Stateflow.Data', 'Name', paramName);
d.Scope = 'Parameter';
end

function delete_block_and_lines(blk)
lh = get_param(blk, 'LineHandles');
f = fieldnames(lh);
for i = 1:numel(f)
    h = lh.(f{i});
    h = h(h > 0);
    for k = 1:numel(h)
        if ishandle(h(k)), delete_line(h(k)); end
    end
end
delete_block(blk);
end
