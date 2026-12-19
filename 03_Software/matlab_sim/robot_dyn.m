function [robot, cfg, dyn] = robot_dyn()
%ROBOT_DYN  DH model of the arm WITH link masses and inertias (rigid body dynamics).
%
%   [robot, cfg, dyn] = robot_dyn()
%
%   robot : robot_dh() model with m, r, I set on every link, taken from the
%           CAD mass properties in Assem1_DataFile.m, so robot.rne / robot.inertia /
%           robot.gravload describe the same plant as Assem1.slx.
%           Motor inertia, gear ratio and friction are left at zero here:
%           they belong to the actuator model (actuator_params.m).
%   cfg   : as returned by robot_dh().
%   dyn   : struct with the per-link values, for reports:
%           dyn.mass (1x6 kg), dyn.com (6x3 m, link frame), dyn.I (3x3x6 kg*m^2).
%
%   Link i is the CAD part moved by joint i:
%     1 Base_joint, 2 Shoulder, 3 Elbow, 4 Wrist_roll, 5 Wrist_yaw, 6 Wrist_pitch.
%   The fixed Base part carries no load and is ignored.
%
%   NOTE: the CAD has no materials assigned, so smimport uses 1000 kg/m^3.
%   Assem1_DataFile.m is scaled by scale_smidata_mass to a total of
%   cfg.massRef = 50 kg (the NEURA MAiRA's weight), i.e. one uniform density
%   of about 6300 kg/m^3 standing in for structure + motors + gearboxes.
%   Results stay placeholders until real materials and drive masses are in
%   the CAD.
%
%   Verified against Simscape computed torques by verify_dynamics.m.
%
%   See also ROBOT_DH, VERIFY_DYNAMICS, SM_PART_POSES.

[robot, cfg] = robot_dh();
smiData = load_smidata();

parts = {'Base_joint', 'Shoulder', 'Elbow', 'Wrist_roll', 'Wrist_yaw', 'Wrist_pitch'};
Tparts = sm_part_poses(smiData, cfg.qSimHome);           % CAD pose = DH q = 0

dyn.mass = zeros(1,6);
dyn.com  = zeros(6,3);
dyn.I    = zeros(3,3,6);
for i = 1:6
    % Constant pose of the part frame in DH link frame {i}, taken at q = 0.
    T_world_link = cfg.T_world_base * SerialLink(robot.links(1:i)).fkine(zeros(1,i)).T;
    T_link_part  = T_world_link \ Tparts(:,:,i+1);
    R = T_link_part(1:3,1:3);

    s = smiData.Solid(strcmp([smiData.Solid.ID], parts{i} + "*:*Default"));
    com = T_link_part * [s.CoM(:)/1000; 1];              % mm -> m, into link frame

    % Simscape inertia about the CoM, axes parallel to the part frame:
    % MoI = [Ixx Iyy Izz], PoI = [Iyz Izx Ixy] (kg*mm^2).
    Ip = [s.MoI(1) s.PoI(3) s.PoI(2);
          s.PoI(3) s.MoI(2) s.PoI(1);
          s.PoI(2) s.PoI(1) s.MoI(3)] * 1e-6;            % -> kg*m^2
    I  = R * Ip * R';

    L = robot.links(i);
    L.m  = s.mass;
    L.r  = com(1:3)';
    L.I  = (I + I') / 2;                                 % remove rounding asymmetry
    L.Jm = 0;  L.G = 1;  L.B = 0;  L.Tc = [0 0];

    dyn.mass(i)   = s.mass;
    dyn.com(i,:)  = com(1:3)';
    dyn.I(:,:,i)  = L.I;
end

robot.gravity = [0 0 9.80665];                           % same g as Assem1.slx
end

function smiData = load_smidata() %#ok<STOUT> set by the data script
% Run the export's data script in this workspace (it defines smiData).
Assem1_DataFile;
end
