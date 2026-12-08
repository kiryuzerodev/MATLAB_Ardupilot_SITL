% COde to plot the variation of CL and CDi - own
params = INDI_DATCOM_RascalParams();
params.GE_H_GROUND = 1499;
V = 20;
alpha = -0.5*pi/180; 
dh = 0.8:0.1:5;
CL = zeros(size(dh));
CDi = zeros(size(dh));
for k = 1:numel(dh)
    X = [0; 0; -(params.GE_H_GROUND + dh(k)); V*cos(alpha); 0; V*sin(alpha); cos(alpha/2); 0; sin(alpha/2); 0; 0; 0; 0];
    [~, ~, hw_b] = SITL_ContactPhysiscs(X, params);
    C = DATCOM_GroundEffect_Scaler(hw_b, DATCOM_Wings(X, V, alpha, 0, params), 1, params);
    CL(k) = C(3); CDi(k) = C(1) - params.W_CDMIN;
end
C = DATCOM_GroundEffect_Scaler(-1, DATCOM_Wings(X, V, alpha, 0, params), 1, params);   % free air
figure('WindowStyle','docked')
plot(dh, CL, 'LineWidth', 2); hold on
plot(dh([1 end]), C(3)*[1 1], 'k--')
grid on
ylabel('Wing C_L')
xlabel('CG height above virtual ground (m)')
legend('In ground effect', 'Free air')
title('Wing lift against height, \alpha = -0.5 deg')

figure('WindowStyle','docked')
plot(dh, CDi, 'LineWidth', 2); hold on
plot(dh([1 end]), (C(1) - params.W_CDMIN)*[1 1], 'k--')
grid on
ylabel('Wing C_{Di}')
xlabel('CG height above virtual ground (m)')
legend('In ground effect', 'Free air')
title('Induced drag against height, \alpha = -0.5 deg')