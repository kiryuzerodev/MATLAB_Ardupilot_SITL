function [F_Aero, M_Aero] = DATCOM_AeroForces(alpha, beta, qbar, eps_t, C_W, C_HT, C_VT, C_F, params)
% Puts the component coefficients together and gives the aerodynamic force
% and moment vectors in the body frame, moments about the CG.
% Every input vector is C = [CD; CY; CL; Cl; Cm; Cn]
%   C_W  : wing + aileron, after the wing GroundEffect_Scaler
%   C_HT : horizontal tail + elevator, after the tail GroundEffect_Scaler
%   C_VT : vertical tail + rudder
%   C_F  : fuselage
% eps_t comes from HoriTail. No small angle assumption anywhere
S = params.S;
b = params.b;
c = params.c;
% Tail and fin coefficients on the wing area
kt = params.HT_ETA*params.HT_S/S;
kv = params.VT_ETA*params.VT_S/S;
CL_t = kt*C_HT(3);
CD_t = kt*C_HT(1) + kv*C_VT(1);     % fin drag goes with the tail drag, as in the thesis
CY_v = kv*C_VT(2);
% Lift and drag: the tail forces are tilted by eps_t
CL = C_W(3) + CL_t*cos(eps_t) - CD_t*sin(eps_t);
CD = C_W(1) + C_F(1) + CD_t*cos(eps_t) + CL_t*sin(eps_t);
CY = CY_v;
% Moments about the CG: own moments + force times arm
Cl = C_W(4);
Cm = C_W(5) + C_F(5) + (params.W_ARM/c)*(C_W(3)*cos(alpha) + C_W(1)*sin(alpha)) ...
    - (params.HT_ARM/c)*(CL_t*cos(alpha - eps_t) + CD_t*sin(alpha - eps_t));
Cn = C_W(6) - (params.VT_ARM/b)*CY_v;
% Forces: wind -> body
F_wind = qbar*S*[-CD; CY; -CL];
ca = cos(alpha); sa = sin(alpha);
cb = cos(beta);  sb = sin(beta);
% Directly from Brian and Lewis textbook
C_wind2body = [ca*cb,-ca*sb,-sa;sb,cb, 0;sa*cb, -sa*sb,  ca];
F_Aero = C_wind2body*F_wind;
% Moments: thrust moment is NOT here, the Propulsion block has it
M_Aero = qbar*S*[b*Cl; c*Cm; b*Cn];
end