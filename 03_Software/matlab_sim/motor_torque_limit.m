function Tmax = motor_torque_limit(wMotor, Tpull0, wCorner, wMax)
%MOTOR_TORQUE_LIMIT  Available stepper torque at a given motor speed (pull-out curve).
%
%   Tmax = motor_torque_limit(wMotor, Tpull0, wCorner, wMax)
%
%   Simplified hybrid-stepper curve, typical of a datasheet pull-out curve:
%     |w| <= wCorner           : Tmax = Tpull0               (flat region)
%     wCorner < |w| < wMax     : Tmax falls along a hyperbola (~ constant power)
%                                scaled so it reaches 0 at wMax
%     |w| >= wMax              : Tmax = 0
%
%   wMotor may be a vector; the other inputs are scalars or the same size.
%   Code-generation compatible (used inside the Simulink actuator block).
%
%   See also ACTUATOR_PARAMS.

w    = abs(wMotor);
hyp  = Tpull0 .* wCorner ./ max(w, wCorner);          % constant-power falloff
fade = max(0, (wMax - w) ./ (wMax - wCorner));        % pulls the curve to 0 at wMax
Tmax = min(hyp, Tpull0) .* min(1, fade);
Tmax(w >= wMax) = 0;
end
