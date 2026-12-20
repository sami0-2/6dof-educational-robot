function [FO, TO, FT, TT] = tool_object_forces(grip, RO, wO, pO, vO, RT, wT, pT, vT, wc)
%TOOL_OBJECT_FORCES  Table contact and gripper hold on the cube (runs in arm_control.slx).
%
%   [FO, TO, FT, TT] = tool_object_forces(grip, RO, wO, pO, vO, RT, wT, pT, vT, wc)
%
%   All vectors in the Simscape World frame (Y up). Inputs from Transform
%   Sensors: cube (RO rotation, wO angular velocity, pO position, vO velocity)
%   and TCP (RT, wT, pT, vT). grip: 0 open .. 1 closed. wc = workcell().
%   Outputs: force/torque on the cube (FO, TO) and on the TCP (FT, TT).
%
%   TABLE: penalty contact. When the cube's bottom is below the table top by
%   pen, the table pushes up with k*pen - c*v (never pulls). While touching,
%   sideways motion and spin are damped, so a cube left on the table stays
%   put (a crude stand-in for friction).
%
%   GRIPPER: while closed, a stiff spring-damper pulls the cube to the grasp
%   pose: centre at the TCP, upright when the tool points down (cube frame =
%   tool frame turned 180 deg about x). grip scales it, so closing over
%   W.grip.tRamp takes hold gradually. The TCP gets the equal and opposite
%   force, plus the couple from the force acting at the cube centre rather
%   than at the TCP, so the arm feels exactly what the cube feels.
%
%   See also BUILD_ARM_CONTROL, WORKCELL.

pO = pO(:); vO = vO(:); wO = wO(:); pT = pT(:); vT = vT(:); wT = wT(:);
up = [0; 1; 0];

% Table contact
FO = zeros(3,1); TO = zeros(3,1);
pen = wc.tableZ - (pO(2) - wc.obj.size/2);
if pen > 0
    Fn = max(wc.contact.k*pen - wc.contact.c*vO(2), 0);
    FO = Fn*up - wc.contact.ct*(vO - vO(2)*up);
    TO = -wc.contact.cr*wO;
end

% Gripper hold
Rdes = RT * [1 0 0; 0 -1 0; 0 0 -1];
Re = Rdes * RO.';                       % rotation still needed to reach Rdes
eR = 0.5 * [Re(3,2) - Re(2,3); Re(1,3) - Re(3,1); Re(2,1) - Re(1,2)];
Fg = grip * (wc.grip.k*(pT - pO) - wc.grip.c*(vO - vT));
Tg = grip * (wc.grip.kr*eR - wc.grip.cr*(wO - wT));
FO = FO + Fg;
TO = TO + Tg;
FT = -Fg;
TT = -Tg - cross(pO - pT, Fg);
end
