function W = workcell()
%WORKCELL  Work cell for the task demos: table, tool, object, canvas.
%
%   W = workcell()
%
%   Everything is in the DH base frame (metres, z up, origin at the centre
%   of the base's floor face), except where a field says otherwise.
%
%   THE CELL
%     A table in front of the arm, top at W.tableZ. On it:
%     - a 50 mm cube (0.2 kg) at pick spot A, to be moved to place spot B
%       and turned 90 deg on the way (pick-and-place task);
%     - a 400 x 500 mm canvas to be spray-painted one colour (painting task);
%     - for the Tower of Hanoi task, three blocks on three spots (W.hanoi).
%
%   THE TOOL (simulation only; the CAD has no end effector yet)
%     A simple parallel two-finger gripper on the flange, with a small
%     airbrush nozzle in the middle of its palm pointing along the tool
%     axis. One tool does both tasks: grip with the fingers, paint with the
%     nozzle. Tool frame z points out of the flange (towards the fingertips).
%
%       flange face --- palm (50 mm) --- fingers (70 mm) ---|
%                       nozzle at the palm face (W.tool.nozzle)
%                       grasp centre = TCP, 25 mm above the fingertips
%
%   W.tool fields: mass, com (CoM distance from the flange face along tool
%   z), palm / finger sizes, tcp (grasp centre), nozzle, openHalf / closedHalf
%   (finger position from the centre line, open and holding the cube).
%
%   Payload budget: tool 0.3 kg + cube 0.2 kg = 0.5 kg, the design payload
%   of size_actuators (actuator_params act.payloadMass). Tool-down poses load
%   the wrist little (the weight acts along the tool axis).
%
%   The tool is part of the simulated arm in every run (build_arm_control),
%   and the controller knows its mass (control_params), as a real robot's
%   "tool data" setting would.
%
%   See also TASK_PICK_PLACE, TASK_PAINT, TASK_HANOI, PLAN_TASK, RUN_TASKS.

% --- Table ---------------------------------------------------------------
W.tableZ = 0.20;                       % table top height, m (base top is at 0.10)

% --- Tool: gripper + airbrush -------------------------------------------
W.tool.palmMass   = 0.20;              % kg, palm + airbrush
W.tool.fingerMass = 0.05;              % kg, each finger
W.tool.palm   = [0.09 0.05 0.05];      % m, palm block [x y z] (z = along tool axis)
W.tool.finger = [0.012 0.03 0.07];     % m, one finger [x y z]; fingers slide along tool x
W.tool.mass   = W.tool.palmMass + 2*W.tool.fingerMass;      % 0.3 kg
W.tool.com    = (W.tool.palmMass*W.tool.palm(3)/2 + ...
                 2*W.tool.fingerMass*(W.tool.palm(3) + W.tool.finger(3)/2)) / W.tool.mass;
                                       % m from the flange face along tool z (0.045)
W.tool.tcp    = W.tool.palm(3) + W.tool.finger(3) - 0.025;   % grasp centre, 0.095 m
W.tool.nozzle = W.tool.palm(3);        % airbrush nozzle at the palm face, 0.05 m
W.tool.openHalf   = 0.045;             % m, finger inner face from the centre line, open
W.tool.closedHalf = 0.025;             % m, closed on the 50 mm cube

% --- Object --------------------------------------------------------------
W.obj.size = 0.05;                     % m, cube edge
W.obj.mass = 0.20;                     % kg (tool + cube = 0.5 kg, the design payload)
W.obj.pickXY  = [0.50 -0.40];          % m, spot A (cube centre, on the table)
W.obj.placeXY = [0.50  0.40];          % m, spot B
W.obj.pickYaw  = 0;                    % rad, cube yaw about z at A
W.obj.placeYaw = pi/2;                 % rad, required yaw at B (turned 90 deg)
W.obj.lift = 0.15;                     % m, approach / retreat height above the grasp

% Table contact for the object (penalty spring + damping, simulation only)
W.contact.k  = 3e4;                    % N/m, table stiffness
W.contact.c  = 300;                    % N*s/m, normal damping
W.contact.ct = 30;                     % N*s/m, sideways (sticky) damping on the table
W.contact.cr = 0.05;                   % N*m*s/rad, rotational damping on the table

% Gripper hold (fingers closed: object pulled to the grasp pose)
W.grip.k  = 2e4;                       % N/m
W.grip.c  = 150;                       % N*s/m
W.grip.kr = 20;                        % N*m/rad
W.grip.cr = 0.15;                      % N*m*s/rad
W.grip.tRamp = 0.2;                    % s, fingers close / open in this time

% --- Canvas and spray -----------------------------------------------------
W.canvas.center = [0.65 0];            % m, xy of the canvas centre on the table
W.canvas.size   = [0.40 0.50];         % m, [x y] extent
W.canvas.z      = W.tableZ + 0.002;    % m, painted surface (2 mm board)
W.spray.standoff = 0.15;               % m, nozzle to canvas
W.spray.sigma    = 0.020;              % m, spray footprint (Gaussian sigma) at the standoff
W.spray.spacing  = 0.030;              % m, between strokes (1.5 sigma: even overlap)
W.spray.speed    = 0.25;               % m/s, stroke speed
W.spray.ramp     = 0.05;               % m, accelerate / decelerate outside the canvas
W.spray.overrun  = 0.04;               % m, stroke continues past the canvas edge (spray on)
W.spray.thickness = 50;                % um, target mean dry thickness

% --- Tower of Hanoi (task_hanoi) ------------------------------------------
% Three square wooden blocks (no pegs to thread: a "peg" is a marked spot on
% the table), stacked largest at the bottom on spot A, to be moved to spot C
% one block at a time, never a larger block on a smaller one. Block 1 is the
% largest. Each fits the open gripper (90 mm) and is gripped across its width.
% The largest weighs 0.2 kg, like the cube, so the 0.5 kg design payload holds.
W.hanoi.n       = 3;
W.hanoi.width   = [0.080 0.065 0.050]; % m, square side of blocks 1..3
W.hanoi.height  = 0.040;               % m, every block
W.hanoi.density = 780;                 % kg/m^3 (beech): 0.200 / 0.132 / 0.078 kg
W.hanoi.mass    = W.hanoi.density * W.hanoi.width.^2 * W.hanoi.height;
W.hanoi.pegXY   = [0.40 -0.30; 0.40 0; 0.40 0.30];   % m, spots A, B, C (clear of the canvas)
W.hanoi.from    = 1;                   % start spot (A)
W.hanoi.to      = 3;                   % goal spot (C)
% Grasp high on the block: block centre 10 mm below the TCP, so the
% fingertips (25 mm below the TCP) stay 5 mm above the block's bottom face
% and never reach the block underneath.
W.hanoi.graspOff  = 0.010;             % m, block centre below the TCP while held
W.hanoi.clearance = 0.04;              % m, fingertips above the full tower while travelling
W.hanoi.color = [0.80 0.25 0.15; 0.95 0.65 0.15; 0.20 0.55 0.80];   % red, amber, blue

% --- Ready pose: tool pointing down above the table ---------------------
W.readyTcp = [0.45 0 0.55];            % m
end
