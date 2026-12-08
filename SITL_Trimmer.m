function [x0, u0, A, B, z] = SITL_Trimmer(V, h, params, z)
% Trims the plant for level flight at airspeed V (m/s) and CG height h (m
% above home) with fminsearch, then linearizes it. Longitudinal, 5 states.
%   x = [u; w; q; theta; h]     u = [deltaE; deltaT]
% The propeller speed is NOT a state of A and B. It is trimmed along with
% everything else and then taken out by assuming it always sits at its
% steady value (it settles in about 15 ms, far faster than the aircraft).
% z (optional, in and out) = [alpha; deltaE; deltaT; omega/1000]: pass the
% z of the last trim back in and the next trim starts from it (much faster)
if nargin < 4
    z = [0; -0.1; 0.2; 0.4];
end
% Level flight: theta = alpha, q = 0
state = @(z) [V*cos(z(1)); V*sin(z(1)); 0; z(1); h; 1000*z(4)];
cost  = @(z) sum(([1; 1; 1; 0; 0; 1e-3].*Plant(state(z), z(2:3), params)).^2);
opt = optimset('TolX', 1e-10, 'TolFun', 1e-18, 'MaxFunEvals', 2e4, 'MaxIter', 2e4);
z = fminsearch(cost, z, opt);
if cost(z) > 1e-16
    z = fminsearch(cost, z, opt);       % second pass from the first answer
end
if cost(z) > 1e-10
    fprintf('SITL_Trimmer: NOT trimmed at V = %.1f, h = %.2f (cost %.1e)\n', V, h, cost(z));
end
x6 = state(z);
u0 = z(2:3);
% Linearize with central differences (6 states, propeller speed is the 6th)
A6 = zeros(6,6);
B6 = zeros(6,2);
for i = 1:6
    d = zeros(6,1);
    d(i) = 1e-6*max(1, abs(x6(i)));
    A6(:,i) = (Plant(x6 + d, u0, params) - Plant(x6 - d, u0, params))/(2*d(i));
end
for i = 1:2
    d = zeros(2,1);
    d(i) = 1e-6;
    B6(:,i) = (Plant(x6, u0 + d, params) - Plant(x6, u0 - d, params))/(2*d(i));
end
% Take the propeller speed out: set its derivative to zero and solve for it
s = 1:5;
A = A6(s,s) - A6(s,6)*A6(6,s)/A6(6,6);
B = B6(s,:) - A6(s,6)*B6(6,:)/A6(6,6);
x0 = x6(s);
end

function xdot = Plant(x, u, params)
% One evaluation of the plant, same functions and wiring as the Simulink
% model. Gear and contact forces are left out (in the air they are zero)
% x = [u; w; q; theta; h; omega]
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