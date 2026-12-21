function build_arm_control(nObj)
%BUILD_ARM_CONTROL  Generate arm_control.slx: the torque-driven arm in closed loop.
%
%   build_arm_control        arm_control.slx, one loose object (the cube)
%   build_arm_control(nObj)  arm_control_<nObj>obj.slx, nObj loose objects
%                            (3: the Tower of Hanoi blocks)
%
%   Starts from Assem1.slx (the CAD export, left unchanged on disk) and
%   saves the result as arm_control.slx (or arm_control_<n>obj.slx).
%   simulate_controller calls it whenever a model is missing or older than
%   its sources; never edit the generated models by hand.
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
%   Tool and work cell (section 2c, sizes from workcell.m): a two-finger
%   gripper with an airbrush on the flange (fingers driven by the Events
%   signal), nObj free boxes (the 50 mm cube, or the Hanoi blocks) on a
%   table, the table and a canvas (visual). Tool_object_forces
%   (tool_object_forces.m) applies the table and stacking contact and, while
%   the gripper is closed, the hold between the held object and the fingers.
%   The Controller gets the held object's weight fraction (Events), and
%   includes that much of the object in its model.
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
%     wc         workcell() (tool, contact and gripper data)
%     ob         the objects: dims (nObj x 3, m), mass (nObj x 1, kg),
%                color (nObj x 3), graspOff (nObj x 1, m)
%     tool_R, tool_p  tool frame {6} in J6's follower frame (3x3, 1x3 m)
%     obj_R0, obj_p0  object start poses in World (3x3xnObj, nObj x 3 m)
%     events_ts  timeseries of [gripper command 0..1, finger position m,
%                held object 1..nObj, model load 0..1 (held mass / cube mass)]
%
%   Run from this folder:  build_arm_control
%
%   See also SIMULATE_CONTROLLER, JOINT_CONTROLLER, ACTUATOR_PARAMS.

if nargin < 1, nObj = 1; end
[~, cfg] = robot_dh();
src = 'Assem1';
mdl = model_name(nObj);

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

%% 2c. Tool (two-finger gripper + airbrush), objects, table and canvas
% All sizes and masses come from the workspace structs wc (= workcell()) and
% ob (the objects), the poses from tool_R/tool_p (tool frame in J6's
% follower frame) and obj_R0/obj_p0 (object start poses in World), all set
% by simulate_controller.
%
%   J6 follower --Tool_mount--> tool frame {6} (flange face, z out)
%       +-- palm (Brick, wc.tool.palmMass)
%       +-- palm face --> 2 x [Prismatic Joint, motion input] --> finger (Brick)
%       +-- TCP (grasp centre) <- TCP_force (gripper reaction), TCP_sensor
%   World --Obj<k>_start--> 6-DOF Joint --> Obj<k> (Brick, free body), k = 1..nObj
%                                            <- Obj<k>_force (contact + gripper), Obj<k>_sensor
%   Table and canvas: visual only, fixed to World.
%
% The fingers move kinematically (position from the Events signal). The
% gripping itself is a force law in the MATLAB Function block
% 'Tool_object_forces': table and object-on-object contact (penalty
% springs) and, while the gripper is closed, a stiff spring-damper pulling
% the held object to the grasp pose, with the equal and opposite wrench on
% the TCP.
sensPH = get_param(sens{1}, 'PortHandles');
fJ6   = sensPH.RConn(1);                 % J6 follower frame (sensor follower)
world = sensPH.LConn(1);                 % World frame (sensor base)
SM = 'sm_lib/';
RT = [SM 'Frames and Transforms/Rigid Transform'];
BS = [SM 'Body Elements/Brick Solid'];
PH = @(h) get_param(h, 'PortHandles');
rigid = @(name, trans, varargin) add_block(RT, [mdl '/' name], ...
    'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', trans, ...
    'TranslationCartesianOffsetUnits', 'm', varargin{:});
brick = @(name, dims, mass, color) add_block(BS, [mdl '/' name], ...
    'BrickDimensions', dims, 'BrickDimensionsUnits', 'm', 'InertiaType', 'CalculateFromGeometry', ...
    'BasedOnType', 'Mass', 'Mass', mass, 'MassUnits', 'kg', 'GraphicDiffuseColor', color);
grey = '[0.35 0.35 0.4]';

% Tool
mount = rigid('Tool_mount', 'tool_p', 'RotationMethod', 'RotationMatrix', 'RotationMatrix', 'tool_R');
add_line(mdl, fJ6, PH(mount).LConn(1));
palmOff = rigid('Palm_centre', '[0 0 wc.tool.palm(3)/2]');
palm = brick('Tool_palm', 'wc.tool.palm', 'wc.tool.palmMass', grey);
add_line(mdl, PH(mount).RConn(1), PH(palmOff).LConn(1));
add_line(mdl, PH(palmOff).RConn(1), PH(palm).RConn(1));
face = rigid('Palm_face', '[0 0 wc.tool.palm(3)]');
add_line(mdl, PH(mount).RConn(1), PH(face).LConn(1));
fingerIn = add_block('nesl_utility/Simulink-PS Converter', [mdl '/Finger_pos_in'], 'Unit', 'm', ...
                     'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', ...
                     'InputFilterTimeConstant', '0.01');
for f = 1:2
    sg = 3 - 2*f;                        % +1, -1: the two fingers face each other
    ax = rigid(sprintf('Finger%d_axis', f), '[0 0 0]', 'RotationMethod', 'StandardAxis', ...
               'RotationStandardAxis', '+Y', 'RotationAngle', num2str(90*sg), 'RotationAngleUnits', 'deg');
    pj = add_block([SM 'Joints/Prismatic Joint'], [mdl sprintf('/Finger%d_slide', f)], ...
                   'MotionActuationMode', 'InputMotion', 'TorqueActuationMode', 'ComputedTorque');
    % Prismatic axis = z of the rotated frame = +/- tool x. Rotated x = -sg * tool z.
    fo = rigid(sprintf('Finger%d_centre', f), ...
               sprintf('[%d*wc.tool.finger(3)/2 0 wc.tool.finger(1)/2]', -sg));
    fb = brick(sprintf('Finger%d', f), '[wc.tool.finger(3) wc.tool.finger(2) wc.tool.finger(1)]', ...
               'wc.tool.fingerMass', grey);
    add_line(mdl, PH(face).RConn(1), PH(ax).LConn(1));
    add_line(mdl, PH(ax).RConn(1), PH(pj).LConn(1));
    add_line(mdl, PH(pj).RConn(1), PH(fo).LConn(1));
    add_line(mdl, PH(fo).RConn(1), PH(fb).RConn(1));
    add_line(mdl, PH(fingerIn).RConn(1), PH(pj).LConn(2));
end
tcp = rigid('TCP', '[0 0 wc.tool.tcp]');
add_line(mdl, PH(mount).RConn(1), PH(tcp).LConn(1));

% Objects: free bodies on 6-DOF joints, starting at obj_p0 / obj_R0
objFrame = zeros(1, nObj);
for k = 1:nObj
    cs = rigid(sprintf('Obj%d_start', k), sprintf('obj_p0(%d,:)', k), 'RotationMethod', 'RotationMatrix', ...
               'RotationMatrix', sprintf('obj_R0(:,:,%d)', k));
    j6 = add_block([SM 'Joints/6-DOF Joint'], [mdl sprintf('/Obj%d_free', k)]);
    body = brick(sprintf('Obj%d', k), sprintf('ob.dims(%d,:)', k), sprintf('ob.mass(%d)', k), ...
                 sprintf('ob.color(%d,:)', k));
    add_line(mdl, world, PH(cs).LConn(1));
    add_line(mdl, PH(cs).RConn(1), PH(j6).LConn(1));
    add_line(mdl, PH(j6).RConn(1), PH(body).RConn(1));
    objFrame(k) = PH(j6).RConn(1);
end

% Table and canvas (visual; World is Y-up: DH (x, y, z) = World (x, -z, y))
tb = rigid('Table_pos', '[0.6 wc.tableZ-0.01 0]');
tbs = brick('Table', '[0.6 0.02 1.2]', '1', '[0.75 0.6 0.45]');
cv = rigid('Canvas_pos', '[wc.canvas.center(1) wc.canvas.z-0.001 -wc.canvas.center(2)]');
cvs = brick('Canvas', '[wc.canvas.size(1) 0.002 wc.canvas.size(2)]', '0.1', '[0.95 0.95 0.92]');
add_line(mdl, world, PH(tb).LConn(1));   add_line(mdl, PH(tb).RConn(1), PH(tbs).RConn(1));
add_line(mdl, world, PH(cv).LConn(1));   add_line(mdl, PH(cv).RConn(1), PH(cvs).RConn(1));

% Sensors (World frame): rotation matrix, angular velocity, position,
% velocity; and the external force/torque input, for each object and the TCP.
names = [arrayfun(@(k) sprintf('Obj%d', k), 1:nObj, 'UniformOutput', false), {'TCP'}];
frames = [objFrame PH(tcp).RConn(1)];
units = {'1', 'rad/s', 'm', 'm/s'};  sig = {'R', 'w', 'p', 'v'};
for s = 1:numel(names)
    nmS = names{s};
    ts = add_block([SM 'Frames and Transforms/Transform Sensor'], [mdl '/' nmS '_sensor'], ...
                   'SenseR', 'on', 'SenseOmega', 'on', 'SenseXYZ', 'on', 'SenseXYZDot', 'on');
    add_line(mdl, world, PH(ts).LConn(1));
    add_line(mdl, frames(s), PH(ts).RConn(1));
    for k = 1:4
        cvb = add_block('nesl_utility/PS-Simulink Converter', [mdl '/' nmS '_' sig{k}], 'Unit', units{k});
        add_line(mdl, PH(ts).RConn(k+1), PH(cvb).LConn(1));
    end
    ef = add_block([SM 'Forces and Torques/External Force and Torque'], [mdl '/' nmS '_force'], ...
                   'EnableForce', 'on', 'ForceResolutionFrame', 'World', ...
                   'EnableTorque', 'on', 'TorqueResolutionFrame', 'World');
    add_line(mdl, frames(s), PH(ef).RConn(1));
    fin = add_block('nesl_utility/Simulink-PS Converter', [mdl '/' nmS '_F_in'], 'Unit', 'N');
    tin = add_block('nesl_utility/Simulink-PS Converter', [mdl '/' nmS '_T_in'], 'Unit', 'N*m');
    add_line(mdl, PH(fin).RConn(1), PH(ef).LConn(1));
    add_line(mdl, PH(tin).RConn(1), PH(ef).LConn(2));
end

% Object signals as one vector each for the force law and the logs: with
% one object the signals go straight through (3x3 R); with several, each
% R becomes a 9x1 column (by columns) and the objects are stacked.
for k = 1:4
    sk = sig{k};
    if nObj == 1
        objSig.(sk) = ['Obj1_' sk '/1'];
        continue
    end
    mx = add_block('simulink/Signal Routing/Mux', [mdl '/Obj_' sk], 'Inputs', num2str(nObj));
    for i = 1:nObj
        srcPort = sprintf('Obj%d_%s/1', i, sk);
        if strcmp(sk, 'R')
            rs = sprintf('Obj%d_R_col', i);
            add_block('simulink/Math Operations/Reshape', [mdl '/' rs], ...
                      'OutputDimensionality', 'Column vector (2-D)');
            add_line(mdl, srcPort, [rs '/1'], 'autorouting', 'on');
            srcPort = [rs '/1'];
        end
        add_line(mdl, srcPort, sprintf('Obj_%s/%d', sk, i), 'autorouting', 'on');
    end
    objSig.(sk) = [get_param(mx, 'Name') '/1'];
end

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
    ['function [u, qdHat, qMeas] = Controller(ref, qSim, grip, ctrl)' newline ...
     '%Joint controller, runs every ctrl.Ts. See joint_controller.m.' newline ...
     '% Simscape joint angles -> DH angles (cfg.fromSim); the controller works in DH.' newline ...
     'q = qSim(:) - ctrl.qSimHome(:);' newline ...
     '[u, qdHat, qMeas] = joint_controller(ref, q, grip, ctrl);' newline], 'ctrl', 'ctrl.Ts');
add_block('simulink/Discrete/Delay', [mdl '/ComputeDelay'], 'DelayLength', '1', ...
          'InitialCondition', '0', 'SampleTime', 'ctrl.Ts');

% Task events: [gripper command 0..1, finger position (m), held object,
% model load (held object's mass / the cube's mass, times the gripper command)]
add_block('simulink/Sources/From Workspace', [mdl '/Events'], 'VariableName', 'events_ts', ...
          'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxEvents'], 'Outputs', '4');
add_line(mdl, 'Events/1', 'DemuxEvents/1', 'autorouting', 'on');
add_line(mdl, 'DemuxEvents/4', 'Controller/3', 'autorouting', 'on');
add_line(mdl, 'DemuxEvents/2', 'Finger_pos_in/1', 'autorouting', 'on');

% Gripper / table / stacking force law (continuous, World frame)
add_matlab_function([mdl '/Tool_object_forces'], ...
    ['function [FO, TO, FT, TT] = Tool_object_forces(grip, held, RO, wO, pO, vO, RT, wT, pT, vT, wc, ob)' newline ...
     '%Forces on the objects (FO, TO) and on the TCP (FT, TT), World frame. See tool_object_forces.m.' newline ...
     '[FO, TO, FT, TT] = tool_object_forces(grip, held, RO, wO, pO, vO, RT, wT, pT, vT, wc, ob);' newline], ...
    {'wc', 'ob'}, '-1');
fIn = {'DemuxEvents/1', 'DemuxEvents/3', objSig.R, objSig.w, objSig.p, objSig.v, ...
       'TCP_R/1', 'TCP_w/1', 'TCP_p/1', 'TCP_v/1'};
for k = 1:numel(fIn)
    add_line(mdl, fIn{k}, sprintf('Tool_object_forces/%d', k), 'autorouting', 'on');
end
add_line(mdl, 'Tool_object_forces/3', 'TCP_F_in/1', 'autorouting', 'on');
add_line(mdl, 'Tool_object_forces/4', 'TCP_T_in/1', 'autorouting', 'on');
for k = 1:2                              % object forces / torques, 3 per object
    dst = {'F', 'T'};
    if nObj == 1
        add_line(mdl, sprintf('Tool_object_forces/%d', k), ['Obj1_' dst{k} '_in/1'], 'autorouting', 'on');
        continue
    end
    dm = ['Demux_obj_' dst{k}];
    add_block('simulink/Signal Routing/Demux', [mdl '/' dm], 'Outputs', mat2str(3*ones(1, nObj)));
    add_line(mdl, sprintf('Tool_object_forces/%d', k), [dm '/1'], 'autorouting', 'on');
    for i = 1:nObj
        add_line(mdl, sprintf('%s/%d', dm, i), sprintf('Obj%d_%s_in/1', i, dst{k}), 'autorouting', 'on');
    end
end

add_line(mdl, 'Reference/1', 'Controller/1', 'autorouting', 'on');
add_line(mdl, 'MuxQ/1', 'Controller/2', 'autorouting', 'on');
add_line(mdl, 'Controller/1', 'ComputeDelay/1', 'autorouting', 'on');
add_line(mdl, 'ComputeDelay/1', 'DemuxU/1', 'autorouting', 'on');

logs = {'MuxQ/1', 'log_q'; 'MuxQd/1', 'log_qd'; 'ComputeDelay/1', 'log_u'; ...
        'Controller/2', 'log_qdHat'; 'MuxUapplied/1', 'log_uApplied'; 'Reference/1', 'log_ref'; ...
        objSig.p, 'log_obj_p'; objSig.R, 'log_obj_R'; 'TCP_p/1', 'log_tcp_p'; ...
        'DemuxEvents/1', 'log_grip'};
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
end

%% -----------------------------------------------------------------------
function mdl = model_name(nObj)
% arm_control (one object, the cube) or arm_control_<n>obj.
if nObj == 1, mdl = 'arm_control'; else, mdl = sprintf('arm_control_%dobj', nObj); end
end

function add_matlab_function(path, code, paramNames, sampleTime)
% MATLAB Function block whose struct parameters come from the workspace.
% sampleTime '-1' = inherited (continuous here), otherwise discrete.
add_block('simulink/User-Defined Functions/MATLAB Function', path);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', path);
ch.Script = code;
if strcmp(sampleTime, '-1')
    ch.ChartUpdate = 'INHERITED';
else
    ch.ChartUpdate = 'DISCRETE';
    ch.SampleTime  = sampleTime;
end
for name = cellstr(paramNames)
    d = ch.find('-isa', 'Stateflow.Data', 'Name', name{1});
    d.Scope = 'Parameter';
end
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
