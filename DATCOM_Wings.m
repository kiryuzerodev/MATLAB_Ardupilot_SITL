function C_W = DATCOM_Wings(X, Va, alpha, beta, params)
% Wing coefficients in free air (Jodeh thesis, Appendix H). No ground effect
% here, the GroundEffect_Scaler does that after this block.
% Every component block gives the same vector: C = [CD; CY; CL; Cl; Cm; Cn]
% CD here is only the minimum drag. The induced drag K*CL^2 is added by the
% GroundEffect_Scaler because it needs the scaled CL
p = X(11);
% Rate non dimensionalization - switched off when the plane is stationary
if Va > 1
    bhat = params.b/(2*Va);
else
    bhat = 0;
end
C_W = zeros(6,1);
C_W(1) = params.W_CDMIN;
C_W(3) = params.W_CL0 + params.W_CLA*alpha;
C_W(4) = params.ROLL_CLB*beta + params.ROLL_CLP*bhat*p;   % dihedral effect + roll damping
C_W(5) = params.W_CM0;                                    % about the wing aerodynamic centre
end