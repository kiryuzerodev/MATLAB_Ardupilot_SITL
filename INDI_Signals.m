function [theta, q_act, qdot_meas, Vdot_meas, deltaE_prev, deltaT_prev] = INDI_Signals(X, XDOT, delta, Vair)
% Basic version: every signal the INDI controller needs, read straight from
% the true plant. No sensor model and no filters yet - that comes later
% X = 13 states, XDOT = their derivatives, delta = [aileron; elevator; rudder; throttle]
q0 = X(7);
q1 = X(8);
q2 = X(9);
q3 = X(10);
% Pitch angle from the quaternion (same formula as SITL_Sensors)
s = 2*(q0*q2 - q3*q1);
if s > 1
    s = 1;
elseif s < -1
    s = -1;
end
theta = asin(s);
% Pitch rate and its derivative
q_act = X(12);
qdot_meas = XDOT(12);
% Rate of change of airspeed = body velocity dotted with body acceleration, over the speed
if Vair > 1
    Vdot_meas = (X(4)*XDOT(4) + X(5)*XDOT(5) + X(6)*XDOT(6))/Vair;
else
    Vdot_meas = 0;
end
% Where the elevator and the throttle actually are right now
deltaE_prev = delta(2);
deltaT_prev = delta(4);
end