function [T, partNames] = sm_part_poses(smiData, qSim)
%SM_PART_POSES  World poses of all CAD parts, following the Simscape joint chain.
%
%   [T, partNames] = sm_part_poses(smiData, qSim)
%
%   smiData : struct from Assem1_DataFile.m (frames in mm).
%   qSim    : 1x6 Simscape joint angles (rad), J1..J6 order (see robot_dh).
%   T       : 4x4x7 poses in the Simscape World frame (m), one per part in
%             partNames order: the fixed Base, then the part moved by J1..J6.
%
%   For each joint: T_follower = T_base * B * Rz(q) * inv(F), with B and F
%   the joint's base and follower frames from smiData.
%
%   See also VERIFY_DH, ROBOT_DYN.

partNames = {'Base', 'Base_joint', 'Shoulder', 'Elbow', 'Wrist_roll', 'Wrist_yaw', 'Wrist_pitch'};
jointIDs  = {'Base-1:-:Base_joint-1', 'Base_joint-1:-:Shoulder-1', ...
             'Shoulder-1:-:Elbow-2',  'Elbow-2:-:Wrist_roll-1', ...
             'Wrist_roll-1:-:Wrist_yaw-1', 'Wrist_yaw-1:-:Wrist_pitch-1'};

T = zeros(4, 4, 7);
T(:,:,1) = rigid(smiData, "RootGround[Base-1]");
for i = 1:6
    B = rigid(smiData, "B[" + jointIDs{i} + "]");
    F = rigid(smiData, "F[" + jointIDs{i} + "]");
    c = cos(qSim(i)); s = sin(qSim(i));
    Rz = [c -s 0 0; s c 0 0; 0 0 1 0; 0 0 0 1];
    T(:,:,i+1) = T(:,:,i) * B * Rz / F;
end
end

function T = rigid(smiData, id)
% 4x4 transform (m) of one smiData.RigidTransform entry (axis-angle, mm).
k  = strcmp([smiData.RigidTransform.ID], id);
rt = smiData.RigidTransform(k);
a  = rt.axis(:); th = rt.angle;
if norm(a) < eps || abs(th) < eps
    R = eye(3);
else
    a = a / norm(a);
    K = [0 -a(3) a(2); a(3) 0 -a(1); -a(2) a(1) 0];
    R = eye(3) + sin(th)*K + (1 - cos(th))*K*K;
end
T = [R rt.translation(:)/1000; 0 0 0 1];   % mm -> m
end
