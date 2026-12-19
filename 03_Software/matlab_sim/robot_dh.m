function [robot, cfg] = robot_dh()
%ROBOT_DH  DH model of the 6-DOF arm, derived from Assem1.xml.
%
%   [robot, cfg] = robot_dh()
%
%   robot : Peter Corke RTB SerialLink, standard DH, metres / radians.
%   cfg   : struct with the mapping between this DH model and the
%           Simscape model Assem1.slx (see fields below).
%
%   CONVENTIONS
%   - DH base frame {0}: origin at the centre of the base's floor face,
%     z0 up, x0 = SolidWorks/Simscape world +X, y0 = world -Z.
%   - q = zeros(1,6) is the CAD pose: arm straight up (tool at z = 1.385 m).
%   - Positive q rotates every joint the same way as the Simscape joint,
%     so the mapping to Simscape is a pure offset: q_sim = q + cfg.qSimHome.
%   - Tool frame {6}: centre of the flange face (top of Wrist_pitch part),
%     z6 along the flange axis.
%
%   GEOMETRY (from the CAD constraints)
%   J1 base yaw      vertical,  shoulder height 0.185 m
%   J2 shoulder      horizontal
%   J3 elbow         horizontal, 0.550 m above J2
%   J4 forearm roll  along forearm
%   J5 wrist bend    0.550 m from J3 along the forearm
%   J6 flange roll   on the forearm axis, flange face 0.100 m past J5 (d6)
%   => Spherical wrist: J4, J5, J6 meet at one point (the wrist centre).
%
%   WRIST OFFSET PATCH: the SolidWorks assembly still mounts Wrist_yaw
%   50 mm to the side (J6 off the forearm axis). Until the CAD is fixed,
%   Assem1_DataFile.m is patched (RigidTransform(10), F[Wrist_roll:Wrist_yaw]
%   z = +25 mm instead of -25 mm) so Simscape matches this spherical model.
%   A fresh export from the FIXED CAD needs no patch; a fresh export from
%   the unfixed CAD brings the offset back (then set d5 = 0.05 here).
%
%   JOINT LIMITS AND SPEEDS (cfg.qlim, cfg.qdMaxRef) come from the NEURA
%   MAiRA datasheet (2022), the robot this arm is partly based on. MAiRA has
%   7 axes; its A3 (upper-arm roll) has no counterpart here, so
%   J1..J6 = A1, A2, A4, A5, A6, A7 (our reading of its layout, not NEURA's).
%   Both arms have q = 0 straight up, so the ranges are symmetric about it.
%   qlim is enforced by ik_robust, ref_trajectory and the hard stops in
%   arm_control.slx; qdMaxRef is only a target, checked by size_actuators.
%   cfg.massRef (50 kg) is the total arm weight the CAD masses are scaled to
%   (scale_smidata_mass), MAiRA being 48-53 kg.
%
%   Verified against the Simscape joint chain by verify_dh.m.
%
%   See also VERIFY_DH, IK_ROBUST, SERIALLINK.

% Joint ranges (deg, symmetric about q = 0) and maximum speeds (deg/s),
% from MAiRA axes A1, A2, A4, A5, A6, A7 (see JOINT LIMITS above).
qRangeDeg  = [360 120 150 270 160 360];
qdMaxDeg   = [120 120 150 200 200 360];
cfg.qlim     = deg2rad([-qRangeDeg' qRangeDeg']);   % 6x2 [min max], rad
cfg.qdMaxRef = deg2rad(qdMaxDeg);                   % 1x6, rad/s (target only)
% Total arm mass, base included (MAiRA: 48-53 kg). scale_smidata_mass scales
% the CAD masses to it; verify_dynamics checks they still add up to it.
cfg.massRef  = 50;                                  % kg

% Standard DH:  theta_i = q_i + offset_i
L(1) = Link('revolute', 'd', 0.185, 'a', 0,    'alpha', -pi/2, 'offset',  0);    % J1 base yaw
L(2) = Link('revolute', 'd', 0,     'a', 0.55, 'alpha',  0,    'offset', -pi/2); % J2 shoulder pitch
L(3) = Link('revolute', 'd', 0,     'a', 0,    'alpha',  pi/2, 'offset',  pi/2); % J3 elbow pitch
L(4) = Link('revolute', 'd', 0.55,  'a', 0,    'alpha',  pi/2, 'offset',  0);    % J4 forearm roll
L(5) = Link('revolute', 'd', 0,     'a', 0,    'alpha', -pi/2, 'offset',  0);    % J5 wrist bend (0.05 before CAD fix)
L(6) = Link('revolute', 'd', 0.10,  'a', 0,    'alpha',  0,    'offset',  0);    % J6 flange roll
for j = 1:6
    L(j).qlim = cfg.qlim(j,:);
end

robot = SerialLink(L, 'name', 'EduArm6');

% Simscape joint angles (rad) when q = 0, i.e. the CAD assembly pose.
% Taken from smiData.RevoluteJoint(:).Rz.Pos in Assem1_DataFile.m,
% reordered J1..J6. J1's -55.5 deg is just how the (round) base part
% happens to be oriented; J3's 180 deg is because Simscape's elbow zero
% is "fully folded back".
cfg.qSimHome = deg2rad([-55.500000000000455, 0, 179.99999999999997, 0, 0, -0.073295405670673844]);

% DH -> Simscape joint angles (works on 1x6 or Nx6 arrays) and back.
cfg.toSim   = @(q)    q    + cfg.qSimHome;
cfg.fromSim = @(qSim) qSim - cfg.qSimHome;

% Pose of DH base frame {0} in the Simscape World frame (World is Y-up).
% p_world = cfg.T_world_base * p_dh
cfg.T_world_base = [1 0 0 0;
                    0 0 1 0;
                    0 -1 0 0;
                    0 0 0 1];

% The Transform Sensor in Assem1.slx measures the Wrist_pitch part origin,
% which is the BOTTOM of the flange: 0.05 m back along tool z from {6}.
cfg.T_tool_sensor = [eye(3) [0; 0; -0.05]; 0 0 0 1];

% Joint names, J1..J6, and the matching Simscape blocks / Demux outputs.
cfg.jointNames     = {'Base yaw', 'Shoulder', 'Elbow', 'Forearm roll', 'Wrist bend', 'Flange roll'};
cfg.simscapeBlocks = {'Revolute2', 'Revolute', 'Revolute1', 'Revolute5', 'Revolute4', 'Revolute3'};
end
