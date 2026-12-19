function act = actuator_params()
%ACTUATOR_PARAMS  Stepper motor + gearbox + magnetic encoder data for J1..J6.
%
%   act = actuator_params()
%
%   Every field is a 1x6 row (J1..J6) unless noted. Joint side = after the
%   gearbox, motor side = before it.
%
%   Drive concept: each joint is a hybrid stepper with a closed-loop
%   (field-oriented) driver, so the controller commands motor TORQUE and the
%   motor never loses steps; it can only run out of torque. Its available
%   torque falls with speed (pull-out curve, see motor_torque_limit.m).
%   A 14-bit magnetic encoder on the motor's rear shaft measures the motor
%   angle; the joint angle is that divided by the gear ratio.
%
%   PLACEHOLDER VALUES: the motor data are typical catalogue values for
%   generic NEMA 42 / 34 / 17 closed-loop hybrid steppers (48-80 V drivers),
%   not a specific datasheet. Replace them with the chosen parts' datasheet
%   values and re-run size_actuators.
%
%   SIZING (2026-12-20, arm scaled to 50 kg, see scale_smidata_mass): picked by
%   searching motor x gear ratio with the size_actuators criteria (<= 80 %
%   load statically and on both test trajectories, and holding the worst
%   gravity torque at the NEURA MAiRA joint speed, cfg.qdMaxRef):
%     J1, J3 : NEMA 34 8.5 N*m, 15:1 - every criterion met (J1/J3 share a part)
%     J2     : NEMA 42 20 N*m, 15:1 - torque met; at full gravity load it
%              holds only ~73 deg/s with margin (MAiRA: 120). No stepper
%              in this model meets that: it needs ~300 W at the shoulder.
%     J4-J6  : NEMA 17, 10:1 (unchanged, well within limits).
%
%   See also MOTOR_TORQUE_LIMIT, SIZE_ACTUATORS, CONTROL_PARAMS.

% --- Motor types ------------------------------------------------------
% Thold  : holding torque (N*m)            Tpull0 : pull-out torque at low speed (N*m)
% wCorner: speed where torque starts to fall (rad/s, motor)
% wMax   : speed where torque reaches zero (rad/s, motor)
% Jm     : rotor inertia (kg*m^2)          mass   : motor mass (kg), for the CAD later
nema42 = struct('name', "NEMA 42 (20 N*m)", 'Thold', 20,  'Tpull0', 16, ...
                'wCorner', 12, 'wMax', 120, 'Jm', 1.09e-3, 'mass', 8.4);
nema34 = struct('name', "NEMA 34 (8.5 N*m)", 'Thold', 8.5, 'Tpull0', 6.8, ...
                'wCorner', 20, 'wMax', 180, 'Jm', 2.7e-4, 'mass', 3.8);
nema17 = struct('name', "NEMA 17 (0.45 N*m)", 'Thold', 0.45, 'Tpull0', 0.35, ...
                'wCorner', 40, 'wMax', 150, 'Jm', 6.8e-6, 'mass', 0.35);
motors = [nema34 nema42 nema34 nema17 nema17 nema17];   % J1..J6

% --- Gearboxes (planetary, two-stage for 15:1) --------------------------
% Peak output torque G*eta*Tpull0: J2 216 N*m, J1/J3 92 N*m. Choose gearbox
% frame sizes rated for that (about 120 mm and 90 mm frames).
act.G   = [15 15 15 10 10 10];          % reduction ratio (motor turns per joint turn)
act.eta = [0.90 0.90 0.90 0.90 0.90 0.90];   % efficiency

% --- Motor data per joint ---------------------------------------------
act.motorName = [motors.name];
act.Thold     = [motors.Thold];
act.Tpull0    = [motors.Tpull0];
act.wCorner   = [motors.wCorner];
act.wMax      = [motors.wMax];
act.Jm        = [motors.Jm];
act.motorMass = [motors.mass];

% Rotor inertia seen at the joint: it spins G times faster, so it counts G^2.
act.Jr = act.Jm .* act.G.^2;            % kg*m^2

% --- Joint friction (gearbox + bearings), joint side --------------------
act.B  = [0.05 0.08 0.05 0.005 0.005 0.005];   % viscous, N*m/(rad/s)
act.Tc = [0.30 0.50 0.30 0.05  0.05  0.05 ];   % Coulomb, N*m

% --- Encoders ----------------------------------------------------------
act.encBits = 14 * ones(1,6);                    % counts per motor turn = 2^14
act.qRes    = 2*pi ./ (2.^act.encBits .* act.G); % joint-angle resolution, rad

% --- Design payload at the flange (sizing only) ------------------------
act.payloadMass = 0.5;                  % kg
act.payloadOffset = 0.05;               % m beyond the flange face, along tool z
end
