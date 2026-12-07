function PWM_CUSTOM = INDI_PWM_Mix(PWM_AP, newPWM_Elevator, newPWM_Throttle)
% Takes the 16 channel PWM vector and replaces only the two channels the
% INDI controller owns: ch2 elevator, ch3 throttle. Everything else passes
PWM_CUSTOM = PWM_AP;
PWM_CUSTOM(2) = newPWM_Elevator;
PWM_CUSTOM(3) = newPWM_Throttle;
end