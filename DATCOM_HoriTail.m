function [C_HT, eps_t] = DATCOM_HoriTail(X, Va, alpha, C_W, k_eps, params)
% Horizontal tail coefficients in free air, WITHOUT the elevator (Jodeh
% thesis, Appendix H). C = [CD; CY; CL; Cl; Cm; Cn], in the local flow at
% the tail, on the wing area.
% C_W must be the wing vector BEFORE its ground effect scaler: the downwash
% uses the free air wing lift. k_eps comes from GroundEffect_Downwash
% eps_t also goes to AeroForces, which tilts the tail forces by it
q = X(12);
% Downwash from the wing, cut down by the ground
eps = (1 - k_eps)*2*C_W(3)/(pi*params.W_AR);
% Pitch rate changes the flow angle at the tail - this is the pitch damping
if Va > 1
    eps_t = eps - q*params.HT_ARM/Va;
else
    eps_t = eps;
end
alpha_t = alpha + params.HT_INC - eps_t;
C_HT = zeros(6,1);
C_HT(1) = params.HT_CDMIN;
C_HT(3) = params.HT_CLA*alpha_t;
end