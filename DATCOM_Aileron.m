function dC_A = DATCOM_Aileron(delta, params)
% Aileron: rolling and yawing moment coefficients (Jodeh thesis, Appendix
% H). Add this to the Wings vector. C = [CD; CY; CL; Cl; Cm; Cn]
% The thesis code has the yaw term as -Cnda*da, kept exactly like that
deltaA = delta(1);
dC_A = zeros(6,1);
dC_A(4) = params.AIL_CLDA*deltaA;
dC_A(6) = -params.AIL_CNDA*deltaA;
end