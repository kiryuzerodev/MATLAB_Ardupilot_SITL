function newPWM_Elevator = INDI_PitchRateController ()
% Extract the inputs

% Define the PI Controller Gains - Not in Params file as it would be hard
% to find. Just add a line in the end to ensure the user looks here instead
KP_q = 5;
KI_q = 1;


% Note: The feedback to this block must be the input delayed by the same
% time as the sensor. So in this case almost by 20Hz. If it doesn't match
% this won't work.

% Implement the Pseudocontrol - v
persistent intErr  % This is the integral error which needs to be saved between every function call
if isempty(intErr)
    intErr = 0;
end

qError = qCommand - qMeasured;
intErr = intErr + qError * sampleTime;
pseudocontrol = KP_q * qError + KI_q * intErr;

end