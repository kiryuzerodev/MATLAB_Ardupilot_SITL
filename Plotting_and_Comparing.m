% Code to plot and compare SITL data and any other model data. Here,
% Shayak's model
clc
close all

MODE = 0;   % 0 = Digital Twin + SITL
% 1 = Digital Twin + SITL + JSBSim
% 2 = Digital Twin only (no Simulink run needed)

%% Digital Twin trace
Trace = readtable("/home/kiryuzerodev/Downloads/Shayak_Model/Zip V2/Trace.csv","VariableNamingRule","preserve");
tS = Trace.("Time (s)");                            % time of the Digital Twin trace
xS = Trace.("Displacement (km)")*1000/0.3048;       % x distance (ft)

%% My Model from Simulink outblock (run Simulink model first)
if MODE ~= 2
    X = squeeze(out.SITL_Log);
    t = out.tout;
    pitch = rad2deg(asin(2*(X(7,:).*X(9,:) - X(10,:).*X(8,:))));
    alt   = -X(3,:)/0.3048;
    Va    = sqrt(X(4,:).^2 + X(5,:).^2 + X(6,:).^2)*3.6;
    xdist = X(1,:)/0.3048;                          % north distance (ft)
end

%% JSBSim run from JSBSim_OpenLoop.m (run that first, same X0 + PWM_TEST as InitFcn)
if MODE == 1
    load(fullfile(getenv('HOME'),'MATLAB Stuff','JSBSim Model','JSB_OpenLoop.mat'), 'JSB');
    JSB.x_ft = cumtrapz(JSB.t, JSB.Vg_ms)/0.3048;   % ground speed integrated = x distance (ft)
end

%% Legend
leg = "Digital Twin";
if MODE ~= 2, leg(end+1) = "SITL"; end
if MODE == 1, leg(end+1) = "JSBSim"; end

%% Pitch
figure; hold on
plot(tS, Trace.("Pitch (degrees)"), "LineWidth",2);
if MODE ~= 2, plot(t, pitch, "LineWidth",2); end
if MODE == 1, plot(JSB.t, JSB.pitch_deg, "LineWidth",2); end
hold off
title("Pitch (deg) 4deg Tail Def - 0.65 downwash - 3.9 Gamrot (Pitch Damping)"); legend(leg); xlabel("Time (s)");
grid on

%% Altitude
figure; hold on
plot(tS, Trace.("Altitude (ft)"), "LineWidth",2);
if MODE ~= 2, plot(t, alt, "LineWidth",2); end
if MODE == 1, plot(JSB.t, JSB.alt_ft, "LineWidth",2); end
hold off
title("Altitude (ft)"); legend(leg); xlabel("Time (s)");
grid on

%% Airspeed
figure; hold on
plot(tS, Trace.("True airspeed (km/hr)"), "LineWidth",2);
if MODE ~= 2, plot(t, Va, "LineWidth",2); end
if MODE == 1, plot(JSB.t, JSB.V_kmh, "LineWidth",2); end
hold off
title("Airspeed (km/h)"); legend(leg); xlabel("Time (s)");
grid on

%% Flight path: altitude vs x distance
figure; hold on
plot(xS, Trace.("Altitude (ft)"), "LineWidth",2);
if MODE ~= 2, plot(xdist, alt, "LineWidth",2); end
if MODE == 1, plot(JSB.x_ft, JSB.alt_ft, "LineWidth",2); end
hold off
title("Flight path - 4deg Tail Def - 0.65 downwash - 3.9 Gamrot (Pitch Damping)"); legend(leg); xlabel("Distance (ft)"); ylabel("Altitude (ft)");
grid on

%% ===== ADD MORE PLOTS HERE =====
% Copy this block, fill in the 3 data lines and the title
% Digital Twin columns: "Angle of attack (degrees)", "Pitch rate (degrees/s)",
%                       "Climb rate (fpm)", "Ground speed (km/hr)", "Thrust (kN)"
% SITL states X: rows 1-3 xyz, 4-6 uvw, 7-10 q0..q3, 11-13 pqr
% JSBSim columns: q_degs, alpha_deg, roll_deg, V_ms, alt_m, hdot_ms, Vg_ms, dE_rad, T_N
%
% figure; hold on
% plot(tS, Trace.("Pitch rate (degrees/s)"), "LineWidth",2);
% if MODE ~= 2, plot(t, rad2deg(X(12,:)), "LineWidth",2); end
% if MODE == 1, plot(JSB.t, JSB.q_degs, "LineWidth",2); end
% hold off
% title("Pitch rate (deg/s)"); legend(leg); xlabel("Time (s)");
% grid on