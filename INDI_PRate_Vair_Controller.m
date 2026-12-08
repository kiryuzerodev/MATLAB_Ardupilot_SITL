function [newPWM_Elevator,newPWM_Throttle] = INDI_PRate_Vair_Controller (params, delta_time, rho, Vair, alpha, q_ref, q_act, qdot_meas, Vair_ref, Vdot_meas, deltaE_prev, deltaT_prev, active)
% Extract the parameters - we need this to construct the BinverseHat matrix
m = params.MASS;
Iyy = params.INERTIA_TENSOR(2,2);
qbar_inf = (1/2)*rho*Vair^2;

% Tail parameters - standard forms - no Ground Effect modelling (CMdeltaE =
% 0)
S = params.S;
c = params.c;
VH = params.HT_ARM*params.HT_S/(c*S); % Tail volume ratio - this is where cbar and Sref come in
K = params.HT_K*params.HT_CLA^2; % Tail induced drag factor
deltaE_star = -6*pi/180; % Constant elevator angle that the deltaE^2 term is expanded about (trim value)
eps_t = 2*(params.W_CL0 + params.W_CLA*alpha)/(pi*params.W_AR) - q_act*params.HT_ARM/Vair; % Downwash angle at the tail
A = alpha + params.HT_INC - eps_t; % Tail angle of attack without the elevator
CMdeltaE = -params.HT_ETA*VH*params.ELEV_TAU*(params.HT_CLA*cos(alpha - eps_t) + 2*K*(A + params.ELEV_TAU*deltaE_star)*sin(alpha - eps_t));
CDdeltaE = params.HT_ETA*(params.HT_S/S)*params.ELEV_TAU*(2*K*(A + params.ELEV_TAU*deltaE_star)*cos(eps_t) + params.HT_CLA*sin(eps_t));

% Extract the inputs0
delT = delta_time; % The sample rate in s. 

% Define the PI Controller Gains - Not in Params file as it would be hard
% to find. Just add a line in the end to ensure the user looks here instead

% Pitch Rate Controller
KP_q = 5;
KI_q = 1;

% Airspeed Controller
KP_V = 2.5;
KI_V = 0.5;


% Note: The feedback to this block must be the input delayed by the same
% time as the sensor. So in this case almost by 20Hz. If it doesn't match
% this won't work.

% Implement the Pseudocontrol - v for Pitch Rate
persistent intErr_q  % This is the integral error which needs to be saved between every function call
if isempty(intErr_q)
    intErr_q = 0;
end

q_e = q_ref - q_act;
% Integrate - the error gets added up to make the push stronger
intErr_q = intErr_q + q_e * delT;
v_q = KP_q * q_e + KI_q * intErr_q;

% Similarly for Vair controller 
persistent intErr_V
if isempty(intErr_V)
    intErr_V = 0;
end

V_e = Vair_ref - Vair;
intErr_V = intErr_V + V_e * delT;
v_Vair = KP_V * V_e + KI_V * intErr_V;

% Calculate B inverse
B = [qbar_inf*S*c*CMdeltaE/Iyy, params.Z_T*params.T_MAX/Iyy; 
    -qbar_inf*S*CDdeltaE/m, params.T_MAX*cos(alpha)/m];

if Vair < 5 % B is singular near zero airspeed - hold the previous commands
    del_u = [0; 0];
else
    del_u = B \ ([v_q; v_Vair] - [qdot_meas; Vdot_meas]);
end

% Convert to PWM and Saturate with the hep of 'if' conditions
deltaE = deltaE_prev + del_u(1);
deltaT = deltaT_prev + del_u(2);

if deltaE > params.DE_MAX
    deltaE = params.DE_MAX;
elseif deltaE < params.DE_MIN
    deltaE = params.DE_MIN;
end

if deltaT > 1
    deltaT = 1;
elseif deltaT < 0
    deltaT = 0;
end

% Inverse of SITL_ServoMap (ch2 elevator, ch3 throttle)
if deltaE <= 0
    newPWM_Elevator = params.PWM_TRIM(2) + (deltaE/params.DE_MIN)*(params.PWM_MAX(2) - params.PWM_TRIM(2));
else
    newPWM_Elevator = params.PWM_TRIM(2) - (deltaE/params.DE_MAX)*(params.PWM_TRIM(2) - params.PWM_MIN(2));
end
newPWM_Throttle = params.PWM_TRIM(3) + deltaT*(params.PWM_MAX(3) - params.PWM_MIN(3));

% Not engaged (ArduPilot is flying these channels): keep both integrators
% empty, otherwise they pile up for minutes and the hand over is a mess
if active == 0
    intErr_q = 0;
    intErr_V = 0;
end

end