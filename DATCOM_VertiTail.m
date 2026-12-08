function C_VT = DATCOM_VertiTail(X, Va, beta, params)
% Vertical tail coefficients WITHOUT the rudder (Jodeh thesis, Appendix H).
% C = [CD; CY; CL; Cl; Cm; Cn], on the wing area. No ground effect on the fin
r = X(13);
% Yaw rate changes the flow angle at the fin - this is the yaw damping
if Va > 1
    beta_v = -beta + r*params.VT_ARM/Va;
else
    beta_v = -beta;
end
C_VT = zeros(6,1);
C_VT(1) = params.VT_CDMIN;
C_VT(2) = params.VT_CLA*beta_v;
end