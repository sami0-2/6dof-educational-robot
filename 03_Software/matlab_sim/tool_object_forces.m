function [FO, TO, FT, TT] = tool_object_forces(grip, held, RO, wO, pO, vO, RT, wT, pT, vT, wc, ob)
%TOOL_OBJECT_FORCES  Table/stack contact and gripper hold on the objects (runs in arm_control.slx).
%
%   [FO, TO, FT, TT] = tool_object_forces(grip, held, RO, wO, pO, vO, RT, wT, pT, vT, wc, ob)
%
%   All vectors in the Simscape World frame (Y up). N loose objects (boxes):
%   the cube of the pick-and-place task (N = 1) or the Tower of Hanoi blocks.
%     grip : gripper command, 0 open .. 1 closed
%     held : which object the fingers close on (1..N; 0 = none)
%     RO   : object rotations, 3x3 (N = 1) or 9N x 1 (each 3x3 stacked by columns)
%     wO, pO, vO : angular velocity, position, velocity, 3N x 1
%     RT, wT, pT, vT : the TCP's rotation (3x3), angular velocity, position, velocity
%     wc   : workcell() (contact and gripper constants)
%     ob   : the objects: ob.dims (N x 3, [x y z] size in the object frame,
%            z = up), ob.graspOff (N x 1, object centre this far below the TCP
%            along the tool axis while held)
%   Outputs: force/torque on each object (FO, TO, 3N x 1) and on the TCP (FT, TT).
%
%   TABLE: penalty contact. When an object's bottom is below the table top by
%   pen, the table pushes up with k*pen - c*v (never pulls). While touching,
%   sideways motion and spin are damped, so an object left on the table stays
%   put (a crude stand-in for friction).
%
%   STACKING: the same law between two objects whose footprints overlap: the
%   lower one's top face acts as a table for the upper one, and the lower one
%   gets the equal and opposite force (and damping torque). Only face-on
%   contact (objects upright, the upper one sinking less than half a block
%   height); objects do not push each other sideways and cannot tip.
%
%   GRIPPER: while closed, a stiff spring-damper pulls the held object to the
%   grasp pose: centre ob.graspOff below the TCP along the tool axis, upright
%   when the tool points down (object frame = tool frame turned 180 deg about
%   x). grip scales it, so closing over W.grip.tRamp takes hold gradually.
%   The TCP gets the equal and opposite force, plus the couple from the force
%   acting at the object's centre rather than at the TCP, so the arm feels
%   exactly what the object feels.
%
%   See also BUILD_ARM_CONTROL, WORKCELL, TASK_HANOI.

pO = reshape(pO, 3, []); vO = reshape(vO, 3, []); wO = reshape(wO, 3, []);
R  = reshape(RO, 3, 3, []);
pT = pT(:); vT = vT(:); wT = wT(:);
n  = size(pO, 2);
up = [0; 1; 0];
F  = zeros(3, n); T = zeros(3, n);
h  = ob.dims(:,3);

% Table contact
for i = 1:n
    pen = wc.tableZ - (pO(2,i) - h(i)/2);
    if pen > 0
        Fn = max(wc.contact.k*pen - wc.contact.c*vO(2,i), 0);
        F(:,i) = Fn*up - wc.contact.ct*(vO(:,i) - vO(2,i)*up);
        T(:,i) = -wc.contact.cr*wO(:,i);
    end
end

% Object on object (World x = DH x, World z = -DH y)
for i = 1:n-1
    for j = i+1:n
        if pO(2,i) >= pO(2,j), a = i; b = j; else, a = j; b = i; end   % a above b
        overlap = abs(pO(1,a) - pO(1,b)) < (ob.dims(a,1) + ob.dims(b,1))/2 && ...
                  abs(pO(3,a) - pO(3,b)) < (ob.dims(a,2) + ob.dims(b,2))/2;
        pen = (pO(2,b) + h(b)/2) - (pO(2,a) - h(a)/2);
        if overlap && pen > 0 && pen < min(h(a), h(b))/2
            vr = vO(:,a) - vO(:,b);
            Fn = max(wc.contact.k*pen - wc.contact.c*vr(2), 0);
            Fab = Fn*up - wc.contact.ct*(vr - vr(2)*up);
            Tab = -wc.contact.cr*(wO(:,a) - wO(:,b));
            F(:,a) = F(:,a) + Fab;  T(:,a) = T(:,a) + Tab;
            F(:,b) = F(:,b) - Fab;  T(:,b) = T(:,b) - Tab;
        end
    end
end

% Gripper hold on the held object
FT = zeros(3,1); TT = zeros(3,1);
k = round(held);
if k >= 1 && k <= n
    dG = RT(:,3) * ob.graspOff(k);      % TCP -> grasp centre (tool z points down)
    pG = pT + dG;
    vG = vT + cross(wT, dG);
    Rdes = RT * [1 0 0; 0 -1 0; 0 0 -1];
    Re = Rdes * R(:,:,k).';             % rotation still needed to reach Rdes
    eR = 0.5 * [Re(3,2) - Re(2,3); Re(1,3) - Re(3,1); Re(2,1) - Re(1,2)];
    Fg = grip * (wc.grip.k*(pG - pO(:,k)) - wc.grip.c*(vO(:,k) - vG));
    Tg = grip * (wc.grip.kr*eR - wc.grip.cr*(wO(:,k) - wT));
    F(:,k) = F(:,k) + Fg;
    T(:,k) = T(:,k) + Tg;
    FT = -Fg;
    TT = -Tg - cross(pO(:,k) - pT, Fg);
end
FO = F(:);
TO = T(:);
end
