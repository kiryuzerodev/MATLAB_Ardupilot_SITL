function active = INDI_Engage(armed, mode, Vair)
% Decides when the INDI controller owns the elevator and the throttle
% 1 = INDI flies them, 0 = ArduPilot does. Same rule as SITL_ControlSelect
% (armed and not MANUAL) plus a minimum airspeed: the B matrix is useless
% at low speed, so ArduPilot keeps both channels on the runway
V_ENGAGE = 10;      % m/s
active = 0;
if armed == 1 && mode ~= 0 && Vair > V_ENGAGE
    active = 1;
end
end