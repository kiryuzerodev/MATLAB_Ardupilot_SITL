function [newPWM_Elevator,newPWM_Throttle] = INDI_PRate_Vair_Controller (params)
% Extract the parameters - we need this to construct the BinverseHat matrix
m = params.MASS;
Iyy = params.INERTIA_TENSOR(2,2);
qbar_inf = (1/2)*rho*Vair^2;

% Tail parameters - standard forms - no Ground Effect modelling (CMdeltaE =
% 0)





% Extract the inputs0
delT = delta_time; % The sample rate in s. 

% Define the PI Controller Gains - Not in Params file as it would be hard
% to find. Just add a line in the end to ensure the user looks here instead

% Pitch Rate Controller
KP_q = 5;
KI_q = 1;

% Airspeed Controller
KP_V = 10;
KI_V = 3;


% Note: The feedback to this block must be the input delayed by the same
% time as the sensor. So in this case almost by 20Hz. If it doesn't match
% this won't work.

% Implement the Pseudocontrol - v for Pitch Rate
persistent intErr  % This is the integral error which needs to be saved between every function call
if isempty(intErr)
    intErr = 0;
end

q_e = q_ref - q_act;
% Integrate - the error gets added up to make the push stronger
intErr = intErr + q_e * delT;
v_q = KP_q * q_e + KI_q * intErr;

% Similarly for Vair controller 

v_Vair = ...;

% Calculate B inverse
B = [Cmdeltae Tmax; 
    -CDeltaE TmaxCosAlpaha term comes here];

del_u = B \ ([v_q; v_Vair] - [qdot_meas; Vdot_meas]);

% Convert to PWM and Saturate with the hep of 'if' conditions

end