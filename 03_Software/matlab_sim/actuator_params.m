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
%   PLACEHOLDER VALUES: the motor data are typical for generic NEMA 23 /
%   NEMA 17 hybrid steppers, not a specific datasheet. Replace them with the
%   chosen parts' datasheet values and re-run size_actuators.
%
%   See also MOTOR_TORQUE_LIMIT, SIZE_ACTUATORS, CONTROL_PARAMS.

% --- Motor types ------------------------------------------------------
% Thold  : holding torque (N*m)            Tpull0 : pull-out torque at low speed (N*m)
% wCorner: speed where torque starts to fall (rad/s, motor)
% wMax   : speed where torque reaches zero (rad/s, motor)
% Jm     : rotor inertia (kg*m^2)          mass   : motor mass (kg), for the CAD later
nema23 = struct('name', "NEMA 23 (2.0 N*m)", 'Thold', 2.0,  'Tpull0', 1.6, ...
                'wCorner', 30, 'wMax', 160, 'Jm', 4.8e-5, 'mass', 1.0);
nema17 = struct('name', "NEMA 17 (0.45 N*m)", 'Thold', 0.45, 'Tpull0', 0.35, ...
                'wCorner', 40, 'wMax', 150, 'Jm', 6.8e-6, 'mass', 0.35);
motors = [nema23 nema23 nema23 nema17 nema17 nema17];   % J1..J6

% --- Gearboxes (planetary) --------------------------------------------
act.G   = [20 50 20 10 10 10];          % reduction ratio (motor turns per joint turn)
act.eta = [0.90 0.85 0.90 0.90 0.90 0.90];   % efficiency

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
