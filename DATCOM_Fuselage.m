function C_F = DATCOM_Fuselage(alpha, params)
% Fuselage coefficients (Jodeh thesis, Appendix H): drag and the nose up
% moment with angle of attack. C = [CD; CY; CL; Cl; Cm; Cn]
C_F = zeros(6,1);
C_F(1) = params.FUS_CD;
C_F(5) = params.FUS_CMA*alpha;
end