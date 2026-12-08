function Test3_OpenLoop()
% Test 3: open loop, no controller.
% The aircraft is trimmed at each starting height, pushed off that height by
% a small amount, and then flown with elevator and throttle held at trim.
% Plots height, pitch angle and airspeed against time.
% Longitudinal only, same plant as SITL_Trimmer
% x = [u; w; q; theta; h; omega]     u = [deltaE; deltaT]
params = INDI_DATCOM_RascalParams();
params.P_PROP_ON = 1;
params.GE_H_GROUND = 1499;
V    = 20;              % trim airspeed (m/s)
dh0  = [5 3 1.5 0.8];   % starting CG heights above the virtual ground (m)
push = -0.05;           % start this far off the trim height (m), negative = lower
T    = 30;              % run time (s)
dt   = 1/200;           % step (s)
t = 0:dt:T;
N = numel(t);
Y = nan(3, N, numel(dh0));      % rows: height above virtual ground, pitch angle, airspeed
names = cell(1, numel(dh0));
for k = 1:numel(dh0)
    [x0, u0, ~, ~, z] = SITL_Trimmer(V, params.GE_H_GROUND + dh0(k), params);
    x = [x0; 1000*z(4)];
    x(5) = x(5) + push;
    for i = 1:N
        Y(:,i,k) = [x(5) - params.GE_H_GROUND; x(4)*180/pi; sqrt(x(1)^2 + x(2)^2)];
        [k1, hw_b, ht_bt] = Plant(x, u0, params);
        if hw_b <= 0 || ht_bt <= 0      % wing or tail has reached the virtual ground
            fprintf('Start %.1f m: reached the virtual ground at t = %.2f s\n', dh0(k), t(i));
            break
        end
        k2 = Plant(x + dt/2*k1, u0, params);
        k3 = Plant(x + dt/2*k2, u0, params);
        k4 = Plant(x + dt*k3, u0, params);
        x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    end
    names{k} = sprintf('Start %.1f m', dh0(k));
end
labels = {'Height (m)', 'Pitch angle (deg)', 'Airspeed (m/s)'};
titles = {'Height response', 'Pitch angle response', 'Airspeed response'};

for j = 1:3
    figure('WindowStyle', 'docked')
    plot(t, squeeze(Y(j,:,:)), 'LineWidth', 1.5)
    grid on
    xlabel('Time (s)')
    ylabel(labels{j})
    title(titles{j})
    legend(names, 'Location', 'best')
end
xlabel('Time (s)')
legend(names, 'Location', 'best')
subplot(3,1,1)
title(sprintf('Open loop from trim at %g m/s, start pushed %g cm (height is CG above the virtual ground)', V, 100*push))
end

function [xdot, hw_b, ht_bt] = Plant(x, u, params)
X = [0; 0; -x(5); x(1); 0; x(2); cos(x(4)/2); 0; sin(x(4)/2); 0; 0; x(3); 0];
delta = [0; u(1); 0; u(2)];
[rho, a] = SITL_Environment(X, params);
[Va, alpha, beta, qbar] = SITL_AirData(X, zeros(13,1), [0; 0; 0], rho, a);
[~, ~, hw_b, ht_bt] = SITL_ContactPhysiscs(X, params);
C_W0 = DATCOM_Wings(X, Va, alpha, beta, params);
C_W = DATCOM_GroundEffect_Scaler(hw_b, C_W0 + DATCOM_Aileron(delta, params), 1, params);
k_eps = DATCOM_GroundEffect_Downwash(hw_b, ht_bt, params);
[C_HT0, eps_t] = DATCOM_HoriTail(X, Va, alpha, C_W0, k_eps, params);
C_HT = DATCOM_GroundEffect_Scaler(ht_bt, C_HT0 + DATCOM_Elevator(delta, params), 2, params);
C_VT = DATCOM_VertiTail(X, Va, beta, params) + DATCOM_Rudder(delta, params);
C_F = DATCOM_Fuselage(alpha, params);
[F_Aero, M_Aero] = DATCOM_AeroForces(alpha, beta, qbar, eps_t, C_W, C_HT, C_VT, C_F, params);
[F_prop, M_prop, omegadot] = SITL_Propulsion(Va, rho, delta, x(6), params);
XDOT = SITL_6DoFEqns(X, SITL_Gravity(X, params) + F_Aero + F_prop, M_Aero + M_prop, params);
xdot = [XDOT(4); XDOT(6); XDOT(12); x(3); -XDOT(3); omegadot];
end